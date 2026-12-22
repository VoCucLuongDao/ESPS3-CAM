#include "esp_video_capture.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_network.h"
#include <stdlib.h>

static const char* TAG = "VIDEO_CAP";

/* XCLK (LEDC 8 MHz) duoc driver giu chay lien tuc; OV2640 bat internal 2x
 * (CLKRC bit7) de cam bien chay 16 MHz. Khong gate XCLK tung frame: gate lam
 * AEC/AGC khong hoi tu dung (anh toi) va gioi han capture o ~1-4 fps. */

/* Khoá bảo vệ trạng thái slot frame. Đoạn găng chỉ vài lệnh (duyệt 2 slot,
 * gán trạng thái) nên dùng spinlock thay vì mutex: không có timeout, không thể
 * kẹt slot ở FILLING/SENDING như xSemaphoreTake, và an toàn giữa 2 core. */
static portMUX_TYPE _slots_mux = portMUX_INITIALIZER_UNLOCKED;

uint8_t _fps = 1;

/* ================= HÀNG ĐỢI FRAME KHÔNG COPY ==============================
 * 2 slot PSRAM. Trạng thái: FREE -> FILLING -> READY -> SENDING -> FREE.
 * - Task capture chép JPEG đúng 1 lần vào slot đang FILLING rồi ghi header
 *   [uint32 len] ở 4 byte đầu, sau đó chuyển slot sang READY.
 * - Task mạng nhận slot READY mới nhất, chuyển sang SENDING rồi send() thẳng
 *   từ PSRAM (không memcpy lần 2), xong thì trả slot về FREE.
 * - Mọi chuyển trạng thái chỉ giữ spinlock vài µs; KHÔNG memcpy/send
 *   trong mutex -> capture không bao giờ bị send() chặn.
 * - Link chậm: cả 2 slot bận (1 SENDING, 1 READY) -> ghi đè slot READY
 *   bằng frame MỚI NHẤT (đếm vào _frames_dropped), không chạm slot SENDING;
 *   client luôn nhận ảnh gần nhất thay vì tồn frame cũ.
 * ======================================================================== */
#define FRAME_SLOTS 2
/* Header trong slot PSRAM và trên wire: [uint32 len][uint32 seq] + JPEG
 * (FRAME_HDR_BYTES khai báo trong esp_video_capture.h). */

typedef enum { SLOT_FREE = 0, SLOT_FILLING, SLOT_READY, SLOT_SENDING } slot_state_t;

typedef struct {
    uint8_t      *buf;     // [4 byte len][4 byte seq][JPEG]
    size_t        cap;     // sức chứa payload (byte, chưa tính 4 byte header)
    size_t        len;     // độ dài JPEG đã công bố
    uint32_t      seq;
    slot_state_t  state;
} frame_slot_t;

static frame_slot_t _slots[FRAME_SLOTS];
static uint32_t _frame_seq = 0;        // số thứ tự frame đã publish
static uint32_t _frames_dropped = 0;   // bỏ vì hết slot / thiếu bộ nhớ

/* Ngay sau esp_camera_init (boot hoặc re-init khi đổi framesize), vài frame
 * đầu tiên có thể bị lệch đường DVP/DMA dù vẫn có SOI/EOI (nhiễu ngang, nửa
 * trên đen, dải xanh/hồng) hoặc AEC chưa hội tụ. Bỏ frame warm-up trong task
 * capture để client không bao giờ nhận frame hỏng. camera_init() đặt lại = 3. */
static int _warmup_frames = 3;

/* Số liệu chẩn đoán do task capture cập nhật */
static cam_stats_t _stats;

/* Có client đang xem không. Task mạng bật/tắt, task capture đọc để chọn nhịp. */
static volatile bool _stream_active  = false;
static volatile bool _stream_changed = false;

void camera_set_stream_active(bool active)
{
    if (_stream_active != active) {
        _stream_active  = active;
        _stream_changed = true;   // capture reset lại mốc thời gian ngay
    }
}

bool camera_stream_active(void)
{
    return _stream_active;
}

/* ---- API zero-copy cho task mạng -------------------------------------- */

bool camera_frame_acquire(cam_frame_ref_t *out, uint32_t last_seq)
{
    if (out == NULL)
        return false;

    bool ok = false;
    taskENTER_CRITICAL(&_slots_mux);
    int best = -1;
    for (int i = 0; i < FRAME_SLOTS; i++) {
        if (_slots[i].state != SLOT_READY || _slots[i].seq <= last_seq)
            continue;
        if (best < 0 || _slots[i].seq > _slots[best].seq)
            best = i;
    }
    if (best >= 0) {
        _slots[best].state = SLOT_SENDING;
        out->data  = _slots[best].buf;
        out->total = _slots[best].len + FRAME_HDR_BYTES;
        out->seq   = _slots[best].seq;
        ok = true;
    }
    taskEXIT_CRITICAL(&_slots_mux);
    return ok;
}

void camera_frame_release(cam_frame_ref_t *ref)
{
    if (ref == NULL || ref->data == NULL)
        return;

    taskENTER_CRITICAL(&_slots_mux);
    for (int i = 0; i < FRAME_SLOTS; i++) {
        if (_slots[i].buf == ref->data && _slots[i].state == SLOT_SENDING) {
            _slots[i].state = SLOT_FREE;
            break;
        }
    }
    taskEXIT_CRITICAL(&_slots_mux);
    ref->data = NULL;
}

/* Bỏ các frame READY còn sót (sau khi init lại camera / đổi độ phân giải) */
static void slots_drop_ready(void)
{
    taskENTER_CRITICAL(&_slots_mux);
    for (int i = 0; i < FRAME_SLOTS; i++) {
        if (_slots[i].state == SLOT_READY) {
            _slots[i].state = SLOT_FREE;
            _frames_dropped++;
        }
    }
    taskEXIT_CRITICAL(&_slots_mux);
}

/* Trạng thái sức khoẻ camera ở mức thô: +1 = init OK, -1 = đang lỗi/chưa init.
 * Task mạng đọc để đẩy "EVT cam=..." xuống PC khi trạng thái ĐỔI — PC biết
 * ngay camera hỏng mà không cần bấm Read status. */
static volatile int _cam_health = -1;

/* Con trỏ cảm biến đang mở (NULL = chưa init/hỏng). Khai báo sớm để
 * camera_is_ready() dùng được làm cờ "camera sẵn sàng". */
static sensor_t *_sensor = NULL;

/* 8 MHz XCLK + OV2640 internal 2x (CLKRC bit7): sensor clock = 16 MHz.
 * Khong dung XCLK 20 MHz truc tiep vi DVP stream lien tuc gay nhieu WiFi
 * (mat ket noi/auth timeout, camera NO-EOI hang). Driver set_window() ghi
 * CLKRC=0x00 nen phai bat lai bit7 sau moi lan init/set_framesize().
 *
 * Banding filter (COM8 bit5) - theo OV2640 Software Application Notes §5:
 * bat banding filter + REG0C de khu dai sang nhap nhay cua den AC (50/60Hz).
 * BD50/BD60 cap nhat theo xung 16 MHz (driver mac dinh 0xBB/0x9C la cho
 * 24 MHz: 187*16/24=125=0x7D, 156*16/24=104=0x68). REG0C=0x3A bat tu dong
 * chon 50/60Hz theo §5.4. Truong cfg.banding dieu khien (0=off,1=auto). */
/* Bội 2x nội bộ (CLKRC bit7) và xung cảm biến (MHz) lấy từ cấu hình đang áp.
 * FPS OV2640 tỉ lệ thuận xung cảm biến (đo live: 16MHz -> 11fps, 8MHz ->
 * 5.75fps). Cấu hình cũ (không có trường xclk_mhz/clk2x) -> 8MHz x 2 = 16MHz
 * giữ nguyên hành vi cũ; mặc định mới 12MHz x 2 = 24MHz (max OV2640) -> ~15fps. */
static int _cfg_clk2x = 1;
static int _cfg_xclk_mhz = 8;

static void ov2640_apply_xclk_2x(sensor_t *s)
{
    if (s == NULL) return;
    uint8_t clkrc = _cfg_clk2x ? 0x80 : 0x00;
    s->set_reg(s, 0x0111, 0x80, clkrc);
    int after = s->get_reg(s, 0x0111, 0xFF);

    /* BD50/BD60 tính theo xung cảm biến thực (clk_mhz): driver gốc 0xBB/0x9C
     * cho 24 MHz (187/156); tỉ lệ theo MHz để banding đúng khi đổi xung. */
    int mhz = _cfg_xclk_mhz * (_cfg_clk2x ? 2 : 1);
    if (mhz < 8) mhz = 8;
    if (mhz > 24) mhz = 24;
    int bd50 = 187 * mhz / 24;
    int bd60 = 156 * mhz / 24;
    if (bd50 < 1) bd50 = 1;
    if (bd60 < 1) bd60 = 1;
    s->set_reg(s, 0x014F, 0xFF, (uint8_t)bd50);
    s->set_reg(s, 0x0150, 0xFF, (uint8_t)bd60);

    int r50 = s->get_reg(s, 0x014F, 0xFF);
    int r60 = s->get_reg(s, 0x0150, 0xFF);
    _stats.xclk_mhz = _cfg_xclk_mhz;
    _stats.clk2x = _cfg_clk2x;
    ESP_LOGI(TAG, "OV2640 XCLK: %d MHz x %d = %d MHz CLKRC=0x%02X BD50=0x%02X BD60=0x%02X",
             _cfg_xclk_mhz, _cfg_clk2x ? 2 : 1, mhz,
             (unsigned)(after & 0xFF), (unsigned)(r50 & 0xFF), (unsigned)(r60 & 0xFF));
}

/* Banding filter theo OV2640 Software Application Note §5.3/§5.4:
 *   COM8 (0x13, bank1) bit5 = 1  -> bật banding filter
 *   REG0C (0x0C, bank1) = 0x3A   -> tự động chọn 50/60Hz (bit1=1),
 *                                    0x38 = 60Hz, 0x3C = 50Hz
 *   BD50 (0x4F) / BD60 (0x50)    -> số dòng cho 1/100s (1/120s)
 *   REG 0x5A                      -> số bước (step) nhân exposure cho
 *                                    banding; app note §5.4 dùng 0x23 =
 *                                    "3 step cho 50Hz, 4 step cho 60Hz"
 *                                    ở 30fps SVGA/24MHz. Với 16 MHz + HD
 *                                    (=1/2 số dòng của SVGA 24MHz) ta giữ
 *                                    0x23 để exposure luôn là bội của
 *                                    banding (tránh đĩa sáng nhấp nháy).
 * Driver mặc định để BD50/BD60 = 0xBB/0x9C (tính cho 24 MHz): đã đổi sang
 * giá trị theo xung 16 MHz ở ov2640_apply_xclk_2x() (0x7D/0x68). */
static void ov2640_apply_banding(sensor_t *s, int banding)
{
    if (s == NULL) return;
    if (banding) {
        /* App note §5.4: COM8 bit5=1 + REG0C=0x3A auto 50/60Hz detect. */
        s->set_reg(s, 0x0113, 0x20, 0x20);
        s->set_reg(s, 0x010C, 0xFF, 0x3A);
        s->set_reg(s, 0x015A, 0xFF, 0x23);  /* step 50/60Hz (app note §5.4) */
    } else {
        s->set_reg(s, 0x0113, 0x20, 0x00);
    }
    int c8 = s->get_reg(s, 0x0113, 0xFF);
    int r0c = s->get_reg(s, 0x010C, 0xFF);
    int r5a = s->get_reg(s, 0x015A, 0xFF);
    ESP_LOGI(TAG, "OV2640 banding %s: COM8=0x%02X REG0C=0x%02X 0x5A=0x%02X",
             banding ? "ON(auto 50/60Hz)" : "OFF",
             (unsigned)(c8 & 0xFF), (unsigned)(r0c & 0xFF), (unsigned)(r5a & 0xFF));
}

static int clamp_int(int v, int lo, int hi);
static void ov2640_apply_sharpness(sensor_t *s, int level);

/* OV2640 DVP PCLK divider: DSP register R_DVP_SP = 0xD3 (bit7 auto = 0,
 * bits[6:0] = divider). Driver esp32-camera set_window() chọn pclk_div = 12
 * cho mode UXGA (mọi framesize > SVGA, kể cả HD 1280x720) và 8 cho SVGA/CIF.
 * Với divider lớn, PCLK ra DVP/JPEG encoder chậm -> đo thực tế chỉ ~10 fps
 * bất kể crop/exposure (đã kiểm chứng live: mọi độ phân giải/crop đều kẹt
 * đúng ~10.8 fps). Ghi divider nhỏ hơn (4/2/1) tăng PCLK -> FPS tăng.
 * pclk_div == 0 (boost mode) dùng 4; 1..63 ghi thẳng giá trị. */
static void ov2640_apply_pclk_div(sensor_t *s, int pclk_div)
{
    if (s == NULL || s->set_reg == NULL) return;
    int div = clamp_int(pclk_div, 0, 63);
    if (div == 0)
        div = 4;                      /* boost mode: fast PCLK for JPEG */
    s->set_reg(s, 0x00D3, 0xFF, (uint8_t)(div & 0x7F));
    int rb = s->get_reg(s, 0x00D3, 0xFF);
    _stats.pclk_div = (rb < 0) ? div : (rb & 0x7F);
    ESP_LOGI(TAG, "OV2640 DVP PCLK divider -> 0xD3=0x%02X (yeu cau %d, doc lai %02X)",
             (unsigned)(div & 0x7F), pclk_div, (unsigned)(rb & 0xFF));
}

static void ov2640_apply_image_quality(sensor_t *s, int awb, int denoise, int sharpness)
{
    if (s == NULL) return;
    /* AWB: DSP 0xC7 bit4 selects simple gray-world AWB. Default is awb=1
     * (simple, neutral/natural on this module); awb=0 uses advanced AWB which
     * produced a severe magenta tint in live tests. Keep AWB gain enabled so
     * the loop can still correct yellow/green tint. */
    s->set_reg(s, 0x00C7, 0x10, awb ? 0x10 : 0x00);
    s->set_awb_gain(s, 1);
    /* Không ép raw_gma/lenc (CTRL1) hay BPC/WPC (CTRL3) ở đây: các bit đó
     * thuộc cấu hình bpc/wpc/lenc/raw_gma và do camera_apply_cfg() ghi theo
     * đúng giá trị người dùng. Ép chúng bật lại khi chỉ đổi sharpness/denoise/
     * awb sẽ ghi đè lựa chọn bpc=0/wpc=0/lenc=0/raw_gma=0 của client. */
    /* Explicit quality controls: clamp and log read-back so tuning is reproducible. */
    if (denoise < 0) denoise = 0;
    if (denoise > 8) denoise = 8;
    s->set_denoise(s, denoise);
    ov2640_apply_sharpness(s, clamp_int(sharpness, -2, 2));
    ESP_LOGI(TAG, "OV2640 quality: AWB=%s(0xC7=0x%02X) denoise=%d sharp=%d CTRL1=0x%02X CTRL3=0x%02X CTRL0=0x%02X COM8=0x%02X",
             awb ? "simple" : "advanced", (unsigned)(s->get_reg(s, 0x00C7, 0xFF) & 0xFF),
             denoise, clamp_int(sharpness, -2, 2),
             (unsigned)((s->get_reg(s, 0x00C3, 0xFF)) & 0xFF),
             (unsigned)((s->get_reg(s, 0x0087, 0xFF)) & 0xFF),
             (unsigned)(s->get_reg(s, 0x00C2, 0xFF) & 0xFF),
             (unsigned)(s->get_reg(s, 0x0113, 0xFF) & 0xFF));
}

/* Low-light timing per OV2640 datasheet/app note 4.2/14.1:
 * CLKRC[7]=1 (internal 2x), CLKRC[5:0]=clkdiv divides sensor clock.
 * COM1 (0x03 bank1) bits[7:6]: dummy frame control 00=off, 01=1, 10=3, 11=7.
 * REG 0x0F (bank1) = 0x4B enables auto-frame-rate night mode (app note).
 *
 * Night mode (auto frame rate + extra lines) only works with auto exposure:
 * it relies on AEC to adjust 0x2D/0x2E. Khi aec=0 (thủ công), nếu vẫn để
 * night bật thì EXL cũ từ lần auto trước (vd 1248) không được xoá, cộng dồn
 * với aec_value (vd 791 + 1248 = 2039 dòng) và dummy frame làm frame ~300 ms
 * -> FPS kẹt ~3.3 bất kể crop/JPEG. Vì vậy aec_auto=false ép night=0:
 * xoá EXL, tắt dummy frame/auto-frame-rate để aec_value là phơi sáng thật. */
static void ov2640_apply_timing(sensor_t *s, int clkdiv, int night, bool aec_auto)
{
    if (s == NULL) return;
    if (clkdiv < 0) clkdiv = 0;
    if (clkdiv > 7) clkdiv = 7;
    if (night < 0) night = 0;
    if (night > 3) night = 3;
    if (!aec_auto)
        night = 0;
    uint8_t clkrc = (uint8_t)((_cfg_clk2x ? 0x80 : 0x00) | (clkdiv & 0x07));
    s->set_reg(s, 0x0111, 0xFF, clkrc);
    int com1 = s->get_reg(s, 0x0103, 0xFF);
    if (com1 < 0) com1 = 0x0F;
    int com1_new = (com1 & 0x3F) | ((night & 0x03) << 6);
    s->set_reg(s, 0x0103, 0xFF, com1_new);
    s->set_reg(s, 0x010F, 0xFF, night ? 0x4B : 0x00);
    /* App note §14.2.1/14.6: extra lines (0x2D/0x2E) are auto-adjusted when
     * night mode is on. Khi TẮT night mode phải xoá EXL thủ công (cảm biến
     * không tự xoá) — EXL sót (1248..3744) sẽ làm cháy sáng mọi frame. */
    if (!night) {
        s->set_reg(s, 0x012D, 0xFF, 0x00);
        s->set_reg(s, 0x012E, 0xFF, 0x00);
    } else {
        /* Night mode bật: cho phép extra lines tối đa (less gain).
         * 0x3D (COM4) bit6=1 cho phép extra line; 0x0F=0x4B = auto frame
         * rate (§4.2). Giá trị 0x3D mặc định 0x34 → 0x74 (bit6=1). */
        int com4 = s->get_reg(s, 0x013D, 0xFF);
        if (com4 >= 0)
            s->set_reg(s, 0x013D, 0xFF, (com4 | 0x40));
    }
    int exl = ((s->get_reg(s, 0x012E, 0xFF) & 0xFF) << 8) |
              (s->get_reg(s, 0x012D, 0xFF) & 0xFF);
    ESP_LOGI(TAG, "OV2640 timing: CLKRC=0x%02X COM1=0x%02X REG0F=0x%02X EXL=%d",
             (unsigned)clkrc, (unsigned)(s->get_reg(s, 0x0103, 0xFF) & 0xFF),
             (unsigned)(s->get_reg(s, 0x010F, 0xFF) & 0xFF), exl);
}

/* OV2640 driver để trống set_sharpness() (trả -1) nhưng DSP có bộ làm nét
 * thật ở 2 thanh ghi undocumented 0x92/0x93 (bank DSP, không có trong datasheet).
 * Đo thực tế trên module OV2640 này (HD, cùng cảnh, 2 frame/mức):
 *   low5 0x00..0x04: nét nhẹ/sạch, gần như tương đương (hơi tăng nhẹ)
 *   low5 0x08      : mờ rõ rệt (có thể là bit bật noise-reduction)
 *   low5 0x10      : làm nét rất mạnh, dễ tạo quầng/halo
 *   low5 0x1F      : mờ + nhiễu (không dùng)
 *   bit5 0x20 (auto): ảnh mềm và mức nét sau đó không phục hồi được -> KHÔNG dùng
 * Vì vậy slider -2..+2 ánh xạ {0x00, 0x01, 0x02, 0x04, 0x10}: +1 trước đây là
 * 0x08 (mờ) đã được thay bằng 0x04; mặc định 0 = 0x02. Luôn xoá bit5 (manual). */
static void ov2640_apply_sharpness(sensor_t *s, int level)
{
    if (s == NULL) return;
    static const uint8_t k_dsp[5] = {0x00, 0x01, 0x02, 0x04, 0x10};
    int idx = level + 2;
    if (idx < 0) idx = 0;
    if (idx > 4) idx = 4;
    uint8_t bits = k_dsp[idx];
    s->set_reg(s, 0x0092, 0xFF, 0x01);       /* DSP: bat khoi lam net */
    s->set_reg(s, 0x0093, 0x20, 0x00);       /* manual (bit5=0), khong bao gio bat auto */
    s->set_reg(s, 0x0093, 0x1F, bits);       /* muc net [4:0] */
    /* 0x93 không đọc lại đúng giá trị vừa ghi trên module này (luôn trả về
     * 0x05), nên STAT.sh lấy giá trị DSP đã ghi thay vì đọc register. Log
     * vẫn in read-back thô để tham khảo. */
    _stats.sharp = bits;
    int r92 = s->get_reg(s, 0x0092, 0xFF);
    int r93 = s->get_reg(s, 0x0093, 0xFF);
    ESP_LOGI(TAG, "OV2640 sharpness level %d -> DSP 0x92=0x01 0x93 low5=0x%02X (doc lai 0x%02X/0x%02X)",
             level, bits, (unsigned)(r92 & 0xFF), (unsigned)(r93 & 0xFF));
}

/* ================= OV2640 SDE (special digital effects) theo app note §11 ===
 * Cac sequence brightness/contrast/saturation/effect deu ghi qua cap thanh ghi
 * indirect BPADDR=0x7C / BPDATA=0x7D trong bank DSP. Driver esp32-camera ghi
 * tung sequence nguyen khoi (ke ca reg 0x00 = co enable), nen goi lan luot cac
 * setter se ghi de nhau:
 *   reg 0x00: bit2=0x04 contrast/brightness, bit1=0x02 saturation,
 *             bit4=0x18 U/V fixed (effects), bit6=0x40 negative;
 *   reg 0x03/0x04: saturation; 0x05/0x06: special effect;
 *   0x07/0x08: contrast slope; 0x09/0x0A: brightness/contrast offset.
 * Brightness va contrast dung chung 0x09/0x0A: 0x09 = 0x20 + 0x10*B - 0x0A*C
 * (khop bang contrast goc khi B=0), 0x0A=0x06 (che do contrast/brightness).
 * Ta tu ghi ca khoi mot lan, OR cac co enable cua cac tinh nang dang bat, thay
 * vi de tung setter cua driver xoa co cua tinh nang khac. */
static void ov2640_sde_write(sensor_t *s, uint8_t addr, const uint8_t *data, int n)
{
    s->set_reg(s, 0x007C, 0xFF, addr);
    for (int i = 0; i < n; i++)
        s->set_reg(s, 0x007D, 0xFF, data[i]);
}



static int ov2640_sde_read(sensor_t *s, uint8_t addr)
{
    s->set_reg(s, 0x007C, 0xFF, addr);
    return s->get_reg(s, 0x007D, 0xFF);
}

static void ov2640_apply_sde(sensor_t *s, const cam_config_t *c)
{
    if (s == NULL || c == NULL) return;

    static const uint8_t k_contrast08[5] = {0x18, 0x1C, 0x20, 0x24, 0x28};
    static const uint8_t k_sat34[5]      = {0x28, 0x38, 0x48, 0x58, 0x68};
    static const uint8_t k_fx_mode[7]    = {0x00, 0x40, 0x18, 0x18, 0x18, 0x18, 0x18};
    static const uint8_t k_fx_05[7]      = {0x80, 0x80, 0x80, 0x40, 0x40, 0xA0, 0x40};
    static const uint8_t k_fx_06[7]      = {0x80, 0x80, 0x80, 0xC0, 0x40, 0x40, 0xA6};

    int b  = clamp_int(c->brightness, -2, 2);
    int ct = clamp_int(c->contrast, -2, 2);
    int sa = clamp_int(c->saturation, -2, 2);
    int fx = clamp_int(c->effect, 0, 6);

    int bc_active = (b != 0 || ct != 0);
    int sat_active = (sa != 0);
    int fx_bits = k_fx_mode[fx];

    int offset = 0x20 + b * 0x10 - ct * 0x0A;
    if (offset < 0) offset = 0;
    if (offset > 0xFF) offset = 0xFF;

    uint8_t params[8] = {
        k_sat34[sa + 2],          /* 03 saturation U */
        k_sat34[sa + 2],          /* 04 saturation V */
        k_fx_05[fx],              /* 05 effect */
        k_fx_06[fx],              /* 06 effect */
        0x20,                     /* 07 contrast high */
        k_contrast08[ct + 2],     /* 08 contrast low */
        (uint8_t)offset,          /* 09 brightness offset */
        0x06,                     /* 0A contrast/brightness mode */
    };

    uint8_t mode = (uint8_t)((bc_active ? 0x04 : 0x00) |
                             (sat_active ? 0x02 : 0x00) |
                             fx_bits);

    /* Tắt SDE tam thoi, ghi tham so, roi bat lai theo co enable moi. */
    uint8_t zero = 0x00;
    ov2640_sde_write(s, 0x00, &zero, 1);
    ov2640_sde_write(s, 0x03, params, 2);
    ov2640_sde_write(s, 0x05, params + 2, 2);
    ov2640_sde_write(s, 0x07, params + 4, 4);
    ov2640_sde_write(s, 0x00, &mode, 1);

    int r0 = ov2640_sde_read(s, 0x00);
    int r3 = ov2640_sde_read(s, 0x03);
    int r4 = ov2640_sde_read(s, 0x04);
    int r5 = ov2640_sde_read(s, 0x05);
    int r6 = ov2640_sde_read(s, 0x06);
    int r7 = ov2640_sde_read(s, 0x07);
    int r8 = ov2640_sde_read(s, 0x08);
    int r9 = ov2640_sde_read(s, 0x09);
    int ra = ov2640_sde_read(s, 0x0A);
    ESP_LOGI(TAG, "OV2640 SDE b=%d c=%d s=%d fx=%d -> mode=0x%02X "
             "r03/04=%02X/%02X r05/06=%02X/%02X r07-0A=%02X/%02X/%02X/%02X "
             "(doc lai mode=%02X)",
             b, ct, sa, fx, mode, r3 & 0xFF, r4 & 0xFF, r5 & 0xFF, r6 & 0xFF,
             r7 & 0xFF, r8 & 0xFF, r9 & 0xFF, ra & 0xFF, r0 & 0xFF);
}

/* Camera đã init và cảm biến đang truy cập được chưa (dùng _sensor thay cho
 * một cờ riêng: _sensor = NULL ngay khi deinit). */
bool camera_is_ready(void)
{
    return _sensor != NULL;
}

int camera_health(void)
{
    return _cam_health;
}

void camera_stats_get(cam_stats_t *dst)
{
    if (dst != NULL)
        *dst = _stats;
}

/* Buffer JPEG tối đa cho 1 frame: driver dùng w*h/5 (xem cam_hal.c).
 * 2048x1536 / 5 ≈ 629 KB -> đủ cho framesize lớn nhất (QXGA); OV2640 tối đa
 * 1600x1200 nên buffer này cũng dư sức chứa. */
#define JPEG_BUF_MAX (2048 * 1536 / 5)

/* Buffer JPEG của driver tính theo độ phân giải đang dùng (driver mặc định
 * w*h/5). Đặt w*h*2/3 để dư nhiều cho ảnh nhiều chi tiết / nhiễu cao (cảnh
 * tối gain tối đa có thể ra frame 250-500 KB ở 1280x720; buffer cũ 307200 B
 * làm JPEG bị cắt cụt -> cam_hal NO-EOI -> timeout 4 s -> init lại cảm biến
 * -> frame đầu bị lệch dòng). Sàn 64 KB, trần JPEG_BUF_MAX. */
static size_t jpeg_buf_bytes_for(int fs)
{
    if (fs < 0 || fs >= (int)FRAMESIZE_INVALID)
        fs = FRAMESIZE_XGA;
    size_t est = ((size_t)resolution[fs].width * resolution[fs].height * 2u) / 3u;
    if (est < 64u * 1024u)
        est = 64u * 1024u;
    if (est > (size_t)JPEG_BUF_MAX)
        est = (size_t)JPEG_BUF_MAX;
    return est;
}

static size_t jpeg_buf_bytes_for_quality(int fs, int quality)
{
    size_t bytes = jpeg_buf_bytes_for(fs);
    if (quality <= 12 && bytes < (size_t)JPEG_BUF_MAX) {
        size_t extra = bytes / 3u;
        if (extra < 32u * 1024u)
            extra = 32u * 1024u;
        bytes += extra;
        if (bytes > (size_t)JPEG_BUF_MAX)
            bytes = (size_t)JPEG_BUF_MAX;
    }
    return bytes;
}

/* Đọc exposure/gain cho STAT trên OV2640 (bank SENSOR = 1 qua get_reg).
 *   exposure = {REG45[5:0], AEC(0x10)[7:0], REG04[2:0]} -> 0..1200
 *   gain     = GAIN (0x00) thanh ghi thô
 *   ae_manual= COM8 (0x13): bit0 = AEC auto enable                  */
static int ov2640_read_exposure(sensor_t *s)
{
    int r45 = s->get_reg(s, 0x0145, 0xFF);
    int aec = s->get_reg(s, 0x0110, 0xFF);
    int r04 = s->get_reg(s, 0x0104, 0xFF);
    if (r45 < 0 || aec < 0 || r04 < 0)
        return -1;
    return ((r45 & 0x3F) << 10) | ((aec & 0xFF) << 2) | (r04 & 0x03);
}

static int ov2640_read_gain(sensor_t *s)
{
    int g = s->get_reg(s, 0x0100, 0xFF);   // BANK_SENSOR + GAIN(0x00)
    return (g < 0) ? -1 : g;
}

static int ov2640_read_aec_manual(sensor_t *s)
{
    int c8 = s->get_reg(s, 0x0113, 0xFF);  // BANK_SENSOR + COM8(0x13)
    return (c8 < 0) ? -1 : c8;
}

/* Đọc lại các bit cấu hình hiệu lực (read-back) cho STAT. Chỉ gọi từ task
 * capture để mọi truy cập SCCB nằm trong một task. */
static void ov2640_refresh_live_stats(sensor_t *s)
{
    if (s == NULL) return;

    _stats.exposure = ov2640_read_exposure(s);
    _stats.gain     = ov2640_read_gain(s);

    int c8 = ov2640_read_aec_manual(s);
    _stats.ae_manual = c8;
    _stats.aec = (c8 < 0) ? -1 : (c8 & 0x01);
    _stats.agc = (c8 < 0) ? -1 : ((c8 >> 2) & 0x01);

    int c7 = s->get_reg(s, 0x00C7, 0xFF);
    _stats.awb_simple = (c7 < 0) ? -1 : ((c7 >> 4) & 0x01);

    int c3 = s->get_reg(s, 0x00C3, 0xFF);   /* DSP CTRL1 */
    if (c3 >= 0) {
        _stats.raw_gma = (c3 >> 5) & 0x01;
        _stats.lenc    = (c3 >> 1) & 0x01;
    } else {
        _stats.raw_gma = _stats.lenc = -1;
    }

    int d3 = s->get_reg(s, 0x0087, 0xFF);   /* DSP CTRL3 */
    if (d3 >= 0) {
        _stats.bpc = (d3 >> 7) & 0x01;
        _stats.wpc = (d3 >> 6) & 0x01;
    } else {
        _stats.bpc = _stats.wpc = -1;
    }

    /* 0x93 (DSP sharpness) không đọc lại đúng -> _stats.sharp được cập nhật
     * trong ov2640_apply_sharpness() theo giá trị đã ghi. */

    int r04 = s->get_reg(s, 0x0104, 0xFF);
    if (r04 >= 0) {
        _stats.hmirror = (r04 >> 7) & 0x01;
        _stats.vflip   = (r04 >> 6) & 0x01;
    } else {
        _stats.hmirror = _stats.vflip = -1;
    }
}

/* Log cấu hình OV2640 (chỉ đọc, không ghi). */
static void sensor_log_config(sensor_t *s, const cam_config_t *c, bool dump)
{
    (void)c;
    if (!dump || s == NULL)
        return;

    ESP_LOGI(TAG, "OV2640 config: PID=0x%02X mirror=%d flip=%d aec=%d agc=%d",
             (unsigned)(s->id.PID & 0xFF), c ? c->hmirror : 0, c ? c->vflip : 0,
             c ? c->aec : 0, c ? c->agc : 0);

    struct { int reg; const char *name; } regs[] = {
        { 0x0109, "COM2  (DVP output drive)" },
        { 0x0111, "CLKRC (sensor clock)" },
        { 0x0113, "COM8  (AEC/AGC enable)" },
        { 0x0114, "COM9  (AGC gain ceiling)" },
        { 0x00C2, "CTRL0 (DSP AEC/QUALITY)" },
        { 0x00C7, "AWB   (advanced/simple)" },
        { 0x0092, "SHARP (DSP enable)" },
        { 0x0093, "SHARP (DSP level)" },
        { 0x0100, "GAIN  (AGC gain)" },
        { 0x0110, "AEC   (exposure)" },
        { 0x0104, "REG04 (flip/mirror)" },
        { 0x0145, "REG45 (exposure high)" },
    };
    for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
        int v = s->get_reg(s, regs[i].reg, 0xFF);
        if (v >= 0)
            ESP_LOGI(TAG, "  %-26s = 0x%02X", regs[i].name, v & 0xFF);
    }
}

/* ================== KHO CẤU HÌNH DÙNG CHUNG (THREAD-SAFE) ==================
 * Task mạng chỉ ghi vào kho này (nhanh, không chạm phần cứng), task capture
 * đọc ra và áp dụng vào _sensor. Nhờ vậy mọi truy cập SCCB vẫn nằm trong 1 task.
 * ========================================================================= */
static cam_config_t _cfg;
static SemaphoreHandle_t _cfg_mutex = NULL;
static volatile bool _cfg_dirty = false;

/* ---------------------------------------------------------------------------
 * GIỚI HẠN GIÁ TRỊ: mọi cấu hình (từ UI, từ mặc định, từ bất kỳ đâu) đều phải
 * đi qua hàm này trước khi chạm vào cảm biến. Nhờ vậy một dòng CFG sai/thiếu
 * dấu, một giá trị tràn số hay một struct bị copy dở dang cũng không thể làm
 * ghi thanh ghi sai hoặc chia cho 0.
 * ------------------------------------------------------------------------- */
static int clamp_int(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void sanitize_crop_pair(int *a, int *b, int max_value)
{
    int lim = (max_value > 0) ? max_value : 0;
    int va = clamp_int(*a, 0, lim);
    int vb = clamp_int(*b, 0, lim);
    if (lim <= 0) {
        *a = *b = 0;
        return;
    }
    /* a >= b -> sửa a theo b-1 (kẹp 0). Nếu b=0 thì phải nâng b=1 để
     * giữ đúng điều kiện a < b (lim >= 1 ở nhánh này). */
    if (va >= vb) {
        if (vb > 0) {
            va = vb - 1;
        } else {
            va = 0;
            vb = 1;
        }
    }
    *a = va;
    *b = vb;
}

static void cam_config_sanitize(cam_config_t *c)
{
    if (c == NULL) return;

    c->brightness  = clamp_int(c->brightness, -2, 2);
    c->contrast    = clamp_int(c->contrast, -2, 2);
    c->saturation  = clamp_int(c->saturation, -2, 2);
    c->sharpness   = clamp_int(c->sharpness, -2, 2);
    c->ae_level    = clamp_int(c->ae_level, -2, 2);
    c->denoise     = clamp_int(c->denoise, 0, 8);   // driver hỗ trợ 0..8
    c->quality     = clamp_int(c->quality, 0, 63);
    c->framesize   = clamp_int(c->framesize, 0, FRAMESIZE_HD);
    c->gainceiling = clamp_int(c->gainceiling, 0, 6);
    c->wb_mode     = clamp_int(c->wb_mode, 0, 4);
    c->awb         = clamp_int(c->awb, 0, 1);
    c->effect      = clamp_int(c->effect, 0, 6);
    c->hmirror     = clamp_int(c->hmirror, 0, 1);
    c->vflip       = clamp_int(c->vflip, 0, 1);
    c->aec         = clamp_int(c->aec, 0, 1);
    c->agc         = clamp_int(c->agc, 0, 1);
    c->aec_value   = clamp_int(c->aec_value, 0, 1200);
    c->agc_gain    = clamp_int(c->agc_gain, 0, 30);
    c->bpc         = clamp_int(c->bpc, 0, 1);
    c->wpc         = clamp_int(c->wpc, 0, 1);
    c->lenc        = clamp_int(c->lenc, 0, 1);
    c->raw_gma     = clamp_int(c->raw_gma, 0, 1);
    c->aec2        = clamp_int(c->aec2, 0, 1);
    c->clkdiv      = clamp_int(c->clkdiv, 0, 7);
    c->night       = clamp_int(c->night, 0, 3);
    c->banding     = clamp_int(c->banding, 0, 1);
    c->pclk_div    = clamp_int(c->pclk_div, 0, 63);
    c->xclk_mhz    = clamp_int(c->xclk_mhz, 8, 20);
    c->clk2x       = clamp_int(c->clk2x, 0, 1);
    if (c->xclk_mhz * (c->clk2x ? 2 : 1) > 24) {
        /* Vượt max 24 MHz OV2640: tắt 2x (hoặc kẹp xclk)nếu cần */
        if (c->xclk_mhz * 2 > 24) c->clk2x = 0;
        if (c->xclk_mhz > 24) c->xclk_mhz = 24;
    }
    c->fps         = clamp_int(c->fps, 1, 30);
    /* Crop theo TỌA ĐỘ TUYỆT ĐỐI: Left < Right, Bottom < Top, mỗi cạnh nằm
     * trong [0, width-1] / [0, height-1]. Giá trị vượt max -> lấy max; cặp
     * sai thứ tự được sửa theo quy tắc Left>=Right -> Right-1 (nếu Right=0
     * thì Right=1), tương tự Bottom/Top. Cả 4 = 0 được coi là full khung.
     * Firmware áp cửa sổ crop + output JPEG lên DSP OV2640 (xem
     * ov2640_crop_geometry); STAT/log báo crop và kích thước stream thực. */
    int fs = (c->framesize >= 0 && c->framesize < FRAMESIZE_INVALID)
             ? c->framesize : FRAMESIZE_XGA;
    int max_lr = resolution[fs].width;
    int max_tb = resolution[fs].height;
    if (max_lr < 0) max_lr = 0;
    if (max_tb < 0) max_tb = 0;
    int max_x = (max_lr > 0) ? max_lr - 1 : 0;
    int max_y = (max_tb > 0) ? max_tb - 1 : 0;
    c->crop_left   = clamp_int(c->crop_left, 0, max_x);
    c->crop_right  = clamp_int(c->crop_right, 0, max_x);
    c->crop_bottom = clamp_int(c->crop_bottom, 0, max_y);
    c->crop_top    = clamp_int(c->crop_top, 0, max_y);
    if (c->crop_left == 0 && c->crop_right == 0 &&
        c->crop_bottom == 0 && c->crop_top == 0) {
        c->crop_right = max_x;
        c->crop_top = max_y;
    } else {
        sanitize_crop_pair(&c->crop_left, &c->crop_right, max_x);
        sanitize_crop_pair(&c->crop_bottom, &c->crop_top, max_y);
    }
}

void camera_config_defaults(void)
{
    if (_cfg_mutex == NULL)
        _cfg_mutex = xSemaphoreCreateMutex();

    cam_config_t d = {
        .brightness   = 0,              // 0 = neutral (app note §11.3: +2 lam anh bi suong/mo)
        .contrast     = 0,              // 0 = neutral (app note §11.4: +2 mat dai dong)
        .saturation   = 0,              // 0 = neutral (app note §11.2: +2 tang chroma noise)
        .sharpness    = 0,              // 0 = manual 0x02 (net sach); +1 = 0x04, +2 = 0x10 (manh, co halo)
        .ae_level     = 1,              // AE target +1: sang tu nhien, giam clip highlight so voi +2
        .denoise      = 0,              // OV2640 khong ho tro denoise o cap sensor (PC filter xu ly)
        .quality      = 10,             // JPEG quality: so cang nho cang net (q8..q14 da thu)
        .framesize    = FRAMESIZE_HD,   // 1280x720 HD (fs=13)
        .gainceiling  = 2,              // COM9[7:5]=2 -> 8x (driver default, khop app note §14.4);
                                        //   gc=6 (128x) gay nhieu ngang mau xanh/tim trong phong toi
        .wb_mode      = 0,              // auto white balance
        .awb          = 1,              // 1 = simple AWB: trung tinh, khong bi tim/hong nhu advanced (awb=0)
        .effect       = 0,              // khong hieu ung
        .hmirror      = 0,
        .vflip        = 0,
        .aec          = 1,              // auto exposure
        .agc          = 1,              // auto gain
        .aec_value    = 400,
        .agc_gain     = 0,
        .bpc          = 1,              // sua diem anh chet
        .wpc          = 1,              // sua diem anh trang
        .lenc         = 1,              // BAT lens shading correction (chong vignetting goc anh)
        .raw_gma      = 1,
        .aec2         = 0,
        .clkdiv       = 0,
        .night        = 1,              // 1 = auto-frame-rate + extra lines (0x2D/0x2E) khi aec=1:
                                        //   AEC keo dai phoi sang thay vi day gain -> giam grain,
                                        //   JPEG nho hon (live: gain 49->4-9, ~50KB->~31KB, send 250ms->0)
                                        //   Firmware ep night=0 khi aec=0 (manual exposure).
        .pclk_div     = 0,              // 0 = boost: firmware dat PCLK divider nhanh (4) cho JPEG/DVP
        .xclk_mhz     = 8,              // XCLK 8MHz x 2 noi bo = 16 MHz: UU TIEN CHAT LUONG
                                        //   (do live: 16MHz exp cham tran 1247, gain 4-5, anh
                                        //   sach; 24MHz nhanh hon ~15fps nhung AEC phai tang gain
                                        //   len 13 -> nhieu hat/grain khi canh toi). Tinh chinh
                                        //   duoc qua CFG: 12x2=24MHz + night=1 de giu gain thap.
        .clk2x        = 1,              // CLKRC bit7: 1 = internal 2x
        .banding      = 0,              // TAT banding filter: do thuc te tren cam bien nay
                                        // banding=1 gioi han phoi sang ~832 va day gain len ~18-26,
                                        // sinh nhieu cham xanh o vung toi; tat cho anh sach/tu nhien
                                        // hon (exp~1125-1247, gain thap). Van chinh duoc qua CFG.
        .fps          = 20,
        /* Mac dinh moi: dai giua Bottom=180..Top=420 tren frame RAW HD
         * 1280x720 -> Left=0, Right=1279, Bottom=180, Top=420 (1280x240).
         * Giong DEFAULTS/_init_crop_defaults() cua record_new.py; resolution
         * thap hon (h <= 420, tuc 480x320 tro xuong) phia PC fallback full khung. */
        .crop_left    = 0,
        .crop_right   = 1279,
        .crop_top     = 420,
        .crop_bottom  = 180,
    };

    if (_cfg_mutex != NULL) {
        xSemaphoreTake(_cfg_mutex, portMAX_DELAY);
        _cfg = d;
        cam_config_sanitize(&_cfg);
        _cfg_dirty = true;
        xSemaphoreGive(_cfg_mutex);
    } else {
        _cfg = d;
        cam_config_sanitize(&_cfg);
        _cfg_dirty = true;
    }
}

void camera_config_get(cam_config_t *dst)
{
    if (dst == NULL) return;
    if (_cfg_mutex == NULL) {
        *dst = _cfg;
        return;
    }

    if (xSemaphoreTake(_cfg_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        *dst = _cfg;
        xSemaphoreGive(_cfg_mutex);
    } else {
        /* Không lấy được mutex: KHÔNG để dst chứa rác (trước đây caller dùng
         * biến chưa khởi tạo -> ghi thanh ghi cảm biến bằng giá trị rác).
         * Đọc "best effort" là đủ an toàn vì mọi trường đều là int và luôn
         * nằm trong miền hợp lệ. */
        ESP_LOGW(TAG, "camera_config_get: mutex timeout, dùng bản sao không khoá");
        *dst = _cfg;
    }
}

void camera_config_set(const cam_config_t *src)
{
    if (src == NULL || _cfg_mutex == NULL) return;
    if (xSemaphoreTake(_cfg_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        cam_config_t tmp = *src;
        cam_config_sanitize(&tmp);      // chặn giá trị ngoài miền ngay từ cửa vào
        _cfg = tmp;
        _cfg_dirty = true;
        xSemaphoreGive(_cfg_mutex);
    } else {
        ESP_LOGW(TAG, "camera_config_set: mutex timeout, bỏ lần cập nhật này");
    }
}

bool camera_config_take_pending(cam_config_t *dst)
{
    if (dst == NULL || _cfg_mutex == NULL) return false;

    bool changed = false;
    if (xSemaphoreTake(_cfg_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (_cfg_dirty) {
            *dst = _cfg;
            _cfg_dirty = false;
            changed = true;
        }
        xSemaphoreGive(_cfg_mutex);
    }
    return changed;
}

/* Áp toàn bộ cấu hình vào _sensor. Chỉ được gọi từ task capture.
 * Chỉ ghi lại các trường thực sự thay đổi để không làm giật hình khi kéo slider.
 *
 * geometry_done = true khi driver VỪA được esp_camera_init() ở đúng framesize
 * của cấu hình này. Khi đó bỏ qua set_framesize(): đổi framesize/PLL giữa lúc
 * camera đang stream làm khối JPEG + DMA mất đồng bộ (NO-SOI / 0 frame), nên
 * mọi thay đổi độ phân giải phải đi qua init lại camera (xem vòng capture). */
static cam_config_t _applied_cfg;
static bool _applied_valid = false;

/* ================= CROP TRÊN CẢM BIẾN (OV2640 DSP WINDOW) =================
 * Crop tuyệt đối Left/Right/Bottom/Top tính trong không gian ảnh của
 * resolution đang chọn (Bottom/Top tính từ đáy RAW, trước khi xoay). Firmware
 * đặt lại cửa sổ DSP OV2640 (HSIZE/VSIZE/XOFFL/YOFFL/VHYX/TEST) và kích thước
 * JPEG output (ZMOW/ZMOH/ZMHH) để chỉ stream đúng vùng crop -> frame nhỏ hơn,
 * ít byte hơn, FPS gửi tăng. PC chỉ xoay + contain-scale frame nhận được.
 *
 * Toạ độ cửa sổ tính theo không gian "mode" của driver ov2640.c:
 *   - mode UXGA (framesize > SVGA): ratio_table nguyên gốc (1600x1200)
 *   - mode SVGA (CIF < framesize <= SVGA): chia 2
 *   - mode CIF  (framesize <= CIF): chia 4, max_y kẹp 296 như set_framesize()
 * Thanh ghi HSIZE/VSIZE/ZMOW/ZMOH lưu giá trị thực /4; offset XOFFL/YOFFL lưu
 * theo pixel mode (không chia 4). Vì DSP không upscale, cửa sổ input luôn >=
 * output (win_reg >= out_reg). Ảnh JPEG OV2640 xuất theo block 16x8 px (đã
 * kiểm chứng trên phần cứng): firmware làm tròn xuống output width bội 16 và
 * height bội 8 để STAT/log khớp đúng kích thước JPEG thật; cửa sổ sensor là
 * bội 4 px. Kích thước output nhỏ hơn 96x96 không cho frame ổn định, nên được
 * nâng tối thiểu 96x96 (preset nhỏ nhất của driver là 96x96) và căn giữa theo
 * vùng crop yêu cầu. Cả 4 cạnh = 0 vẫn là full khung tương thích client cũ.
 * ========================================================================= */
static const struct {
    int16_t ox, oy, mx, my;
} k_ov2640_ratio_table[] = {
    {   0,   0, 1600, 1200 }, /* 4x3  */
    {   8,  72, 1584, 1056 }, /* 3x2  */
    {   0, 100, 1600, 1000 }, /* 16x10 */
    {   0, 120, 1600,  960 }, /* 5x3  */
    {   0, 150, 1600,  900 }, /* 16x9 */
    {   2, 258, 1596,  684 }, /* 21x9 */
    {  50,   0, 1500, 1200 }, /* 5x4  */
    { 200,   0, 1200, 1200 }, /* 1x1  */
    { 462,   0,  676, 1200 }, /* 9x16 */
};

typedef struct {
    int mode;       /* ov2640_sensor_mode_t: 0=UXGA, 1=SVGA, 2=CIF */
    int win_hreg;   /* HSIZE = window width / 4 (mode pixels) */
    int win_vreg;   /* VSIZE */
    int off_x;      /* XOFFL/VHYX offset in mode pixels (NOT /4) */
    int off_y;
    int out_wreg;   /* ZMOW = output width / 4 (out_w bội 16) */
    int out_hreg;   /* ZMOH = output height / 4 (out_h bội 8) */
    int out_w;      /* JPEG output width  (bội 16, tối thiểu 96) */
    int out_h;      /* JPEG output height (bội 8,  tối thiểu 96) */
    bool full;      /* crop equals full preset frame */
} ov2640_crop_win_t;

static int crop_round_div(int64_t num, int64_t den)
{
    if (den <= 0) return 0;
    if (num >= 0) return (int)((num + den / 2) / den);
    return (int)((num - den / 2) / den);
}

static void ov2640_crop_geometry(int fs, int left, int right,
                                 int bottom, int top, ov2640_crop_win_t *g)
{
    memset(g, 0, sizeof(*g));
    if (fs < 0 || fs >= FRAMESIZE_INVALID) fs = FRAMESIZE_HD;
    int W = (int)resolution[fs].width;
    int H = (int)resolution[fs].height;
    if (W <= 0 || H <= 0) { W = 1280; H = 720; }
    int ar = (int)resolution[fs].aspect_ratio;
    int nratio = (int)(sizeof(k_ov2640_ratio_table) / sizeof(k_ov2640_ratio_table[0]));
    if (ar < 0 || ar >= nratio) ar = 0;

    int mode = 0, div = 1;
    if (fs <= FRAMESIZE_CIF) { mode = 2; div = 4; }
    else if (fs <= FRAMESIZE_SVGA) { mode = 1; div = 2; }

    int base_ox = k_ov2640_ratio_table[ar].ox / div;
    int base_oy = k_ov2640_ratio_table[ar].oy / div;
    int base_w  = k_ov2640_ratio_table[ar].mx / div;
    int base_h  = k_ov2640_ratio_table[ar].my / div;
    if (mode == 2 && base_h > 296) base_h = 296;

    int base_hreg = base_w / 4;
    int base_vreg = base_h / 4;
    if (base_hreg < 1) base_hreg = 1;
    if (base_vreg < 1) base_vreg = 1;
    int base_win_w = base_hreg * 4;
    int base_win_h = base_vreg * 4;
    int full_wreg = W / 4;
    int full_hreg = H / 4;
    if (full_wreg < 1) full_wreg = 1;
    if (full_hreg < 1) full_hreg = 1;

    left   = clamp_int(left, 0, W - 1);
    right  = clamp_int(right, 0, W - 1);
    bottom = clamp_int(bottom, 0, H - 1);
    top    = clamp_int(top, 0, H - 1);

    g->mode = mode;
    g->full = (left == 0 && right == W - 1 &&
               bottom == 0 && top == H - 1);

    if (g->full) {
        g->win_hreg = base_hreg;
        g->win_vreg = base_vreg;
        g->off_x = base_ox;
        g->off_y = base_oy;
        g->out_wreg = full_wreg;
        g->out_hreg = full_hreg;
    } else {
        int span_x = right - left + 1;
        int span_y = top - bottom + 1;
        if (span_x < 1) span_x = 1;
        if (span_y < 1) span_y = 1;

        /* JPEG OV2640 chỉ xuất đủ block 16x8 px; làm tròn xuống để output
         * không vượt quá vùng crop yêu cầu, rồi kẹp tối thiểu 96x96 (dưới
         * ngưỡng này sensor/DMA không trả frame) và không vượt khung full. */
        int max_ow = (W / 16) * 16;
        int max_oh = (H / 8) * 8;
        if (max_ow < 16) max_ow = 16;
        if (max_oh < 8) max_oh = 8;
        int out_w = (span_x / 16) * 16;
        int out_h = (span_y / 8) * 8;
        if (out_w > max_ow) out_w = max_ow;
        if (out_h > max_oh) out_h = max_oh;
        int min_ow = (max_ow >= 96) ? 96 : max_ow;
        int min_oh = (max_oh >= 96) ? 96 : max_oh;
        if (out_w < min_ow) out_w = min_ow;
        if (out_h < min_oh) out_h = min_oh;
        int owr = out_w / 4;
        int ohr = out_h / 4;
        if (owr < 1) owr = 1;
        if (ohr < 1) ohr = 1;
        if (owr > full_wreg) owr = full_wreg;
        if (ohr > full_hreg) ohr = full_hreg;

        int whr = crop_round_div((int64_t)owr * base_win_w, W);
        int wvr = crop_round_div((int64_t)ohr * base_win_h, H);
        if (whr < owr) whr = owr;
        if (wvr < ohr) wvr = ohr;
        if (whr > base_hreg) whr = base_hreg;
        if (wvr > base_vreg) wvr = base_vreg;
        if (whr < owr) whr = owr;          /* base window always >= output */
        if (wvr < ohr) wvr = ohr;

        /* Center the sensor window on the requested crop rectangle. */
        int64_t num_x = 2LL * W * base_ox
                      + (int64_t)(left + right + 1) * base_win_w
                      - (int64_t)whr * 4 * W;
        int off_x = crop_round_div(num_x, 2LL * W);
        int y_sum = 2 * H - 1 - top - bottom; /* crop from top, doubled center */
        int64_t num_y = 2LL * H * base_oy
                      + (int64_t)y_sum * base_win_h
                      - (int64_t)wvr * 4 * H;
        int off_y = crop_round_div(num_y, 2LL * H);

        int max_off_x = base_ox + base_win_w - whr * 4;
        int max_off_y = base_oy + base_win_h - wvr * 4;
        if (max_off_x < base_ox) max_off_x = base_ox;
        if (max_off_y < base_oy) max_off_y = base_oy;
        off_x = clamp_int(off_x, base_ox, max_off_x);
        off_y = clamp_int(off_y, base_oy, max_off_y);

        g->win_hreg = whr;
        g->win_vreg = wvr;
        g->off_x = off_x;
        g->off_y = off_y;
        g->out_wreg = owr;
        g->out_hreg = ohr;
    }
    g->out_w = g->out_wreg * 4;
    g->out_h = g->out_hreg * 4;
}

static bool ov2640_apply_crop_window(sensor_t *s, const ov2640_crop_win_t *g)
{
    if (s == NULL || g == NULL || s->set_res_raw == NULL) return false;
    /* set_res_raw() -> driver set_window(): nạp đúng bảng mode, ghi các thanh
     * ghi cửa sổ DSP, và reset JPEG/DVP + set_pixformat(JPEG). Nó cũng đặt
     * lại CLKRC nên camera_apply_cfg() sẽ gọi lại ov2640_apply_xclk_2x() và
     * toàn bộ thiết lập chất lượng (force_all) sau đó. */
    int ret = s->set_res_raw(s, g->mode, 0, 0, 0,
                             g->off_x, g->off_y,
                             g->win_hreg * 4, g->win_vreg * 4,
                             g->out_wreg * 4, g->out_hreg * 4,
                             false, false);
    int hs = s->get_reg(s, 0x0051, 0xFF);
    int vs = s->get_reg(s, 0x0052, 0xFF);
    int vh = s->get_reg(s, 0x0055, 0xFF);
    int zo = s->get_reg(s, 0x005A, 0xFF);
    int zp = s->get_reg(s, 0x005B, 0xFF);
    int zh = s->get_reg(s, 0x005C, 0xFF);
    ESP_LOGI(TAG, "OV2640 crop window: mode=%d off=(%d,%d) win=%dx%d out=%dx%d "
             "(regs %d,%d off=%d,%d zmo=%d,%d ret=%d; read HSIZE=%02X VSIZE=%02X "
             "VHYX=%02X ZMOW=%02X ZMOH=%02X ZMHH=%02X)",
             g->mode, g->off_x, g->off_y, g->win_hreg * 4, g->win_vreg * 4,
             g->out_w, g->out_h, g->win_hreg, g->win_vreg,
             g->off_x, g->off_y, g->out_wreg, g->out_hreg, ret,
             hs & 0xFF, vs & 0xFF, vh & 0xFF, zo & 0xFF, zp & 0xFF, zh & 0xFF);
    return ret == 0;
}

static void camera_apply_cfg(sensor_t *s, const cam_config_t *c, bool geometry_done)
{
    if (s == NULL || c == NULL) return;

    /* Bản sao đã kẹp miền: không bao giờ ghi giá trị lạ vào cảm biến */
    cam_config_t safe = *c;
    cam_config_sanitize(&safe);
    c = &safe;

    const cam_config_t *p = _applied_valid ? &_applied_cfg : NULL;
#define CFG_DIFF(field) (p == NULL || p->field != c->field)

    ESP_LOGI(TAG, "Apply config: fs=%d q=%d b=%d c=%d s=%d ae=%d sh=%d dn=%d gc=%d wb=%d fx=%d hm=%d vf=%d aec=%d agc=%d aec2=%d clkdiv=%d night=%d band=%d fps=%d%s",
             c->framesize, c->quality, c->brightness, c->contrast, c->saturation,
             c->ae_level, c->sharpness, c->denoise, c->gainceiling, c->wb_mode,
             c->effect, c->hmirror, c->vflip, c->aec, c->agc, c->aec2, c->clkdiv, c->night, c->banding, c->fps,
             geometry_done ? " (geometry do driver dat luc init)" : "");

    // 1. Kích thước khung hình + cửa sổ crop trên cảm biến.
    //    Đổi framesize phải áp lại nên đi qua cơ chế re-init của task capture.
    int fs = (c->framesize >= 0 && c->framesize < FRAMESIZE_INVALID)
             ? c->framesize : FRAMESIZE_XGA;
    ov2640_crop_win_t geo;
    ov2640_crop_geometry(fs, c->crop_left, c->crop_right,
                         c->crop_bottom, c->crop_top, &geo);

    bool geometry_changed = !geometry_done && CFG_DIFF(framesize);
    bool crop_changed = (p != NULL) &&
        (p->crop_left != c->crop_left || p->crop_right != c->crop_right ||
         p->crop_bottom != c->crop_bottom || p->crop_top != c->crop_top);
    bool force_all = geometry_changed || crop_changed;
    bool apply_window = false;

    if (geometry_changed) {
        if (geo.full) {
            s->set_framesize(s, (framesize_t)fs);
            ESP_LOGI(TAG, "Frame size preset #%d -> %dx%d",
                     fs, resolution[fs].width, resolution[fs].height);
        } else {
            apply_window = true;    /* set_res_raw() cũng nạp đúng mode mới */
        }
    } else if (crop_changed) {
        apply_window = true;
    } else if (geometry_done && !geo.full) {
        /* Vừa esp_camera_init() ở full preset; cần đặt cửa sổ crop. */
        apply_window = true;
    }

    if (apply_window) {
        bool ok;
        if (geo.full) {
            /* Trở về full khung: dùng đúng preset driver để giữ status/PLL. */
            ok = (s->set_framesize(s, (framesize_t)fs) == 0);
            ESP_LOGI(TAG, "OV2640 crop window: full preset -> out=%dx%d",
                     geo.out_w, geo.out_h);
        } else {
            ok = ov2640_apply_crop_window(s, &geo);
        }
        if (!ok)
            ESP_LOGW(TAG, "Khong dat duoc cua so crop tren OV2640");
        force_all = true;           /* set_window reset CLKRC/JPEG -> áp lại hết */
    }
    _stats.out_w = geo.out_w;
    _stats.out_h = geo.out_h;
    ESP_LOGI(TAG, "Frame geometry fs=%d crop=%d,%d,%d,%d -> %dx%d%s%s",
             fs, c->crop_left, c->crop_right, c->crop_top, c->crop_bottom,
             _stats.out_w, _stats.out_h,
             geo.full ? " (full)" : " (sensor crop)",
             apply_window ? " [window updated]" : "");

    /* Đổi cửa sổ/crop giữa lúc stream: bỏ frame cũ đã publish và bỏ vài frame
     * warm-up vì set_window() reset DSP/JPEG + PLL (CLKRC bật lại 2x ngay sau). */
    if ((geometry_changed || crop_changed) && p != NULL) {
        _warmup_frames = 2;
        slots_drop_ready();
    }

    _cfg_xclk_mhz = c->xclk_mhz;
    _cfg_clk2x = c->clk2x;
    if (force_all) {
        ov2640_apply_xclk_2x(s);
        ov2640_apply_pclk_div(s, c->pclk_div);  /* set_window dat 0xD3=12 (cham) -> ghi de */
        s->set_whitebal(s, 1);
    }

#define CFG_CHANGED(field) (force_all || CFG_DIFF(field))

    // 2. Chất lượng nén JPEG (0x4407 bit[5:0])
    if (CFG_CHANGED(quality))
        s->set_quality(s, c->quality);

    // 3. Khoi SDE (brightness/contrast/saturation/special effect) - ghi ca khoi
    //    mot lan vi cac tinh nang dung chung thanh ghi enable 0x00 (app note §11).
    if (CFG_CHANGED(brightness) || CFG_CHANGED(contrast) ||
        CFG_CHANGED(saturation) || CFG_CHANGED(effect))
        ov2640_apply_sde(s, c);
    if (CFG_CHANGED(sharpness) || CFG_CHANGED(denoise) || CFG_CHANGED(awb))
        ov2640_apply_image_quality(s, c->awb, c->denoise, c->sharpness);
    if (CFG_CHANGED(wb_mode))     s->set_wb_mode(s, c->wb_mode);

    // 4. Các bộ hiệu chỉnh điểm ảnh / ống kính
    if (CFG_CHANGED(bpc))      s->set_bpc(s, c->bpc);
    if (CFG_CHANGED(wpc))      s->set_wpc(s, c->wpc);
    if (CFG_CHANGED(lenc))     s->set_lenc(s, c->lenc);
    if (CFG_CHANGED(raw_gma))  s->set_raw_gma(s, c->raw_gma);

    // 5. Lật / gương (0x3820, 0x3821)
    if (CFG_CHANGED(hmirror))  s->set_hmirror(s, c->hmirror);
    if (CFG_CHANGED(vflip))    s->set_vflip(s, c->vflip);

    // 6. AEC / AGC: bật auto thì bỏ qua giá trị thủ công
    if (CFG_CHANGED(ae_level))     s->set_ae_level(s, c->ae_level);
    if (CFG_CHANGED(gainceiling))
    {
        /* OV2640: driver ghi đúng COM9[7:5] theo enum gainceiling_t. */
        s->set_gainceiling(s, (gainceiling_t)c->gainceiling);
    }
    if (CFG_CHANGED(aec))
        s->set_exposure_ctrl(s, c->aec ? 1 : 0);
    /* Khi chuyển auto -> thủ công, driver AEC đã ghi đè thanh ghi phơi sáng
     * theo cảnh hiện tại; _applied_cfg vẫn giữ aec_value cũ nên nếu chỉ so
     * sánh giá trị sẽ bỏ qua và cảm biến kẹt ở giá trị auto. Luôn ghi lại giá
     * trị thủ công khi đổi chế độ hoặc đổi giá trị. */
    if (!c->aec && (CFG_CHANGED(aec) || CFG_CHANGED(aec_value)))
        s->set_aec_value(s, c->aec_value);      // 0x3500/0x3501/0x3502
    if (CFG_CHANGED(agc))
        s->set_gain_ctrl(s, c->agc ? 1 : 0);
    if (!c->agc && (CFG_CHANGED(agc) || CFG_CHANGED(agc_gain)))
        s->set_agc_gain(s, c->agc_gain);        // 0x350A/0x350B
    if (CFG_CHANGED(aec2))
        s->set_aec2(s, c->aec2);
    if (CFG_CHANGED(banding))
        ov2640_apply_banding(s, c->banding);
    if (CFG_CHANGED(clkdiv) || CFG_CHANGED(night) || CFG_CHANGED(aec))
        ov2640_apply_timing(s, c->clkdiv, c->night, c->aec != 0);
    if (CFG_CHANGED(pclk_div))
        ov2640_apply_pclk_div(s, c->pclk_div);

    // 7. Đọc lại toàn bộ thanh ghi chính ra log để kiểm chứng cấu hình
    sensor_log_config(s, c, p == NULL || force_all);

    // 8. Tốc độ gửi frame (dùng chung cho task capture và task mạng)
    _fps = (uint8_t)((c->fps > 0 && c->fps <= 30) ? c->fps : 20);

    _applied_cfg = *c;
    _applied_valid = true;
#undef CFG_CHANGED
#undef CFG_DIFF

    ESP_LOGI(TAG, "Camera config applied.");
}

bool camera_init(esp_video_capture_t* cap)
{
    if (cap == NULL)
        return false;

    vTaskDelay(pdMS_TO_TICKS(50));
    // Áp dụng cấu hình DMA và PSRAM do người dùng thiết lập
    cap->config.ledc_channel   = LEDC_CHANNEL_0;
    cap->config.ledc_timer     = LEDC_TIMER_0;
    cap->config.pin_d0         = Y2_GPIO_NUM;
    cap->config.pin_d1         = Y3_GPIO_NUM;
    cap->config.pin_d2         = Y4_GPIO_NUM;
    cap->config.pin_d3         = Y5_GPIO_NUM;
    cap->config.pin_d4         = Y6_GPIO_NUM;
    cap->config.pin_d5         = Y7_GPIO_NUM;
    cap->config.pin_d6         = Y8_GPIO_NUM;
    cap->config.pin_d7         = Y9_GPIO_NUM;
    cap->config.pin_xclk       = XCLK_GPIO_NUM;
    cap->config.pin_pclk       = PCLK_GPIO_NUM;
    cap->config.pin_vsync      = VSYNC_GPIO_NUM;
    cap->config.pin_href       = HREF_GPIO_NUM;
    cap->config.pin_sccb_sda   = SIOD_GPIO_NUM;
    cap->config.pin_sccb_scl   = SIOC_GPIO_NUM;
    cap->config.pin_pwdn       = PWDN_GPIO_NUM;
    cap->config.pin_reset      = RESET_GPIO_NUM;
    cam_config_t boot_cfg;
    camera_config_get(&boot_cfg);
    cam_config_sanitize(&boot_cfg);
    cap->config.xclk_freq_hz   = (uint32_t)boot_cfg.xclk_mhz * 1000000u;  // XCLK MHz từ cấu hình (mặc định 12)
    _cfg_xclk_mhz = boot_cfg.xclk_mhz;
    _cfg_clk2x = boot_cfg.clk2x;

    // Cấu hình định dạng và nén bằng phần cứng
    cap->config.pixel_format   = PIXFORMAT_JPEG;

    int boot_fs = (boot_cfg.framesize >= 0 && boot_cfg.framesize < FRAMESIZE_INVALID)
                  ? boot_cfg.framesize
                  : FRAMESIZE_XGA;
    cap->config.frame_size       = (framesize_t)boot_fs;   // driver dựng đúng ngay từ init
    cap->config.jpeg_buffer_size = jpeg_buf_bytes_for_quality(boot_fs, boot_cfg.quality);
    cap->config.jpeg_quality     = boot_cfg.quality;  // dùng cùng chất lượng với cấu hình khởi động
    ESP_LOGI(TAG, "Camera init quality target: fs=%d q=%d jpeg_buf=%u B",
             boot_fs, boot_cfg.quality, (unsigned)cap->config.jpeg_buffer_size);

    // Chiến lược quản lý Bộ đệm DMA nâng cao trên PSRAM
    cap->config.fb_location    = CAMERA_FB_IN_PSRAM; // Ép buộc lưu trên PSRAM
    cap->config.fb_count       = 2;                  // 2 buffer: DMA ping-pong, khong drop frame khi 20 fps
    cap->config.grab_mode      = CAMERA_GRAB_LATEST;  // CHỈ LẤY KHUNG HÌNH MỚI NHẤT, vứt bỏ khung hình lỗi mất EOI

    // Khởi tạo driver camera phần cứng (Kích hoạt EDMA/LCD_CAM DMA)
    esp_err_t err = esp_camera_init(&cap->config);
    if (err != ESP_OK) {
        /* Buffer JPEG tối đa cần ~629 KB PSRAM (1 frame). Board thiếu PSRAM /
         * PSRAM lỗi thì lùi về buffer mặc định của XGA để camera vẫn chạy.
         * Khi đó khung tuỳ chỉnh lớn hơn buffer sẽ bị driver bỏ (không crash). */
        ESP_LOGW(TAG, "Init voi buffer JPEG toi da that bai (0x%x) - thu lai XGA cung quality=%d",
                 err, cap->config.jpeg_quality);
        cap->config.frame_size       = FRAMESIZE_XGA;
        cap->config.jpeg_buffer_size = jpeg_buf_bytes_for_quality(FRAMESIZE_XGA, boot_cfg.quality);
        err = esp_camera_init(&cap->config);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera initialization failed: 0x%x", err);
        _cam_health = -1;      // báo PC: camera đang lỗi
        cap->is_opened = false;
        return false;
    }
    _cam_health = 1;           // báo PC: camera đã sẵn sàng

    /* Driver vừa reset toàn bộ cảm biến về mặc định (kể cả khi đây là lần
     * init lại sau lỗi DMA). Bắt buộc áp lại từ đầu: trần gain, trần phơi
     * sáng, chất lượng JPEG... Nếu giữ _applied_valid = true thì
     * camera_apply_cfg() tưởng cấu hình không đổi và bỏ qua. */
    _applied_valid = false;

    sensor_t *s = esp_camera_sensor_get();
    if (s != NULL) {

        ESP_LOGI(TAG, "Sensor detected: OV2640 (PID=0x%02X)", (unsigned)(s->id.PID & 0xFF));
        s->set_reg(s, 0x0109, 0x03, 0x00); /* COM2: DVP output drive 1x (giam nhieu) */
        ov2640_apply_xclk_2x(s);           /* XCLK theo cấu hình xclk_mhz x clk2x (<=24 MHz) */
        ov2640_apply_banding(s, boot_cfg.banding);
        ov2640_apply_timing(s, boot_cfg.clkdiv, boot_cfg.night,
                            boot_cfg.aec != 0);

        // BẬT TỰ ĐỘNG ĐỂ CAMERA TỰ CÂN BẰNG ĐỘ SÁNG THEO MÔI TRƯỜNG
        s->set_exposure_ctrl(s, 1);
        s->set_gain_ctrl(s, 1);
        s->set_aec2(s, boot_cfg.aec2); // 0 = driver default, 1 = alternate DSP AEC mode

        // 2. ĐO SÁNG + GIỚI HẠN GAIN THEO CẤU HÌNH KHỞI ĐỘNG
        s->set_ae_level(s, boot_cfg.ae_level);
        s->set_gainceiling(s, (gainceiling_t)boot_cfg.gainceiling);

        // 3. CHUYỂN SANG ĐO SÁNG TOÀN KHUNG HÌNH (AVERAGE METERING)

        // 4. ĐỘ NÉT + KHỬ NHIỄU THEO CẤU HÌNH KHỞI ĐỘNG
        s->set_whitebal(s, 1);
        s->set_wb_mode(s, 0);
        ov2640_apply_image_quality(s, boot_cfg.awb, boot_cfg.denoise, boot_cfg.sharpness);
        /* SDE (brightness/contrast/saturation/effect) duoc ghi ca khoi trong
         * ov2640_apply_sde() qua camera_apply_cfg() ben duoi. */

        vTaskDelay(pdMS_TO_TICKS(1500)); // cho AEC/AGC on dinh sau init

        // 5. ÁP DỤNG CẤU HÌNH TỪ KHO CHUNG (mặc định, có thể chỉnh từ xa qua TCP)
        cam_config_t cfg;
        /* Lấy + xoá dirty trong MỘT lần khoá: nếu CFG mới đến sau bước này,
         * cờ dirty vẫn còn và task capture sẽ áp dụng ngay vòng kế tiếp; nếu
         * CFG mới đến trong lúc init (vd. lúc chờ AEC 1500 ms) thì lấy bản mới
         * nhất thay vì áp bản cũ rồi xoá mất cấu hình mới. */
        if (!camera_config_take_pending(&cfg))
            camera_config_get(&cfg);
        cam_config_sanitize(&cfg);
        /* Nếu esp_camera_init đã dựng đúng framesize chuẩn này thì KHÔNG gọi
         * set_framesize() nữa (tránh đổi PLL/xung giữa lúc DMA đang chạy). */
        bool geometry_done = ((int)cap->config.frame_size == cfg.framesize);
        camera_apply_cfg(s, &cfg, geometry_done);

        // 6. Giữ con trỏ _sensor cho task capture dùng lại khi có cấu hình mới
        _sensor = s;
    }

    ESP_LOGI(TAG, "Camera initialization successful (Resolution: %dx%d, Storage: PSRAM)",
             _stats.out_w, _stats.out_h);

    /* Banner để chắc chắn firmware đang chạy là bản mới nhất (xem log boot):
     * PCLK + hệ số chia, số frame buffer, kích thước buffer JPEG và watchdog
     * phục hồi camera. Nếu các số này khác mong đợi thì bản nạp chưa đúng. */
    ESP_LOGI(TAG, "BUILD: _sensor=OV2640 | fb_count=%d | JPEG buf=%u B | "
             "watchdog no-frame 4000 ms",
             (int)cap->config.fb_count, (unsigned)cap->config.jpeg_buffer_size);

    cap->is_opened = true;
    _warmup_frames = 3;       // bỏ 3 frame đầu sau mỗi lần init/re-init
    return true;
}

bool video_capture_is_opened(esp_video_capture_t* cap) {
    return (cap != NULL && cap->is_opened);
}

// Hàm giả lập cap.read(frame)
bool video_capture_read(esp_video_capture_t* cap, camera_fb_t** frame) {
    if (!video_capture_is_opened(cap) || frame == NULL) return false;

    // Hàm này sẽ block luồng cho đến khi bộ điều khiển DMA điền đầy 1 Frame Buffer trong PSRAM
    *frame = esp_camera_fb_get();
    if (*frame == NULL) {
        ESP_LOGE(TAG, "DMA error can not retrieve a framefrom PSRAM Queue");
        return false;
    }
    return true;
}

// Giải phóng khung hình trả lại cho Pool của bộ điều khiển DMA phần cứng
void video_capture_release_frame(esp_video_capture_t* cap, camera_fb_t* frame) {
    if (frame != NULL) {
        esp_camera_fb_return(frame);
    }
}

void video_capture_close(esp_video_capture_t* cap) {
    if (cap != NULL && cap->is_opened) {
        esp_camera_deinit();
        cap->is_opened = false;
        _sensor = NULL;          // con trỏ _sensor không còn hợp lệ sau deinit
        ESP_LOGI(TAG, "Đã đóng VideoCapture, giải phóng tài nguyên DMA.");
    }
}

static bool capture_apply_pending(esp_video_capture_t *cap, cam_config_t *pending,
                                  TickType_t *frame_tick, TickType_t *last_ok_tick)
{
    if (_sensor == NULL || !camera_config_take_pending(pending))
        return false;

    bool geo_change = _applied_valid && (pending->framesize != _applied_cfg.framesize);
    bool clk_change = _applied_valid &&
        (pending->xclk_mhz != _applied_cfg.xclk_mhz || pending->clk2x != _applied_cfg.clk2x);
    if (geo_change || clk_change) {
        ESP_LOGW(TAG, "Doi %s -> khoi tao lai camera (dong bo JPEG/DMA)",
                 clk_change ? "XCLK" : "do phan giai");
        video_capture_close(cap);
        slots_drop_ready();
        while (!camera_init(cap)) {
            ESP_LOGE(TAG, "Khoi tao lai camera that bai - thu lai sau 5 giay");
            vTaskDelay(pdMS_TO_TICKS(5000));
        }
        *last_ok_tick = xTaskGetTickCount();
        *frame_tick = *last_ok_tick;
        return true;
    }

    camera_apply_cfg(_sensor, pending, false);
    *frame_tick = xTaskGetTickCount();
    return false;
}

static void capture_wait_for_pacing(TickType_t *frame_tick)
{
    uint32_t fps = _fps ? _fps : 20u;
    if (fps > 30u)
        fps = 30u;
    uint32_t period_ms = _stream_active ? (1000u / fps) : 1000u;
    if (period_ms < 20u)
        period_ms = 20u;

    if (!_stream_active) {
        for (uint32_t waited = 0; waited < period_ms && !_stream_changed; waited += 50)
            vTaskDelay(pdMS_TO_TICKS(50));
        *frame_tick = xTaskGetTickCount();
    } else {
        xTaskDelayUntil(frame_tick, pdMS_TO_TICKS(period_ms));
    }
}

static bool capture_publish_frame(camera_fb_t *fb, uint32_t *cnt)
{
    int sid = -1;
    bool replaced_ready = false;
    taskENTER_CRITICAL(&_slots_mux);
    for (int i = 0; i < FRAME_SLOTS; i++) {
        if (_slots[i].state == SLOT_FREE) { sid = i; break; }
    }
    if (sid < 0) {
        for (int i = 0; i < FRAME_SLOTS; i++) {
            if (_slots[i].state == SLOT_READY) { sid = i; replaced_ready = true; break; }
        }
    }
    if (sid >= 0)
        _slots[sid].state = SLOT_FILLING;
    taskEXIT_CRITICAL(&_slots_mux);

    if (sid < 0) {
        if (_stream_active)
            _frames_dropped++;
        return false;
    }

    frame_slot_t *s = &_slots[sid];
    uint8_t *new_buf = s->buf;
    size_t new_cap = s->cap;
    size_t need = (size_t)fb->len + FRAME_HDR_BYTES;
    if (need > new_cap) {
        size_t want = need + fb->len / 4 + 1024;
        uint8_t *tmp = (uint8_t *)heap_caps_realloc(s->buf, want, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (tmp == NULL)
            tmp = (uint8_t *)heap_caps_realloc(s->buf, want, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
        if (tmp == NULL) {
            if (_stream_active)
                _frames_dropped++;
            ESP_LOGW("CAM_TASK", "No buffer for %u-byte frame, dropped", (unsigned)fb->len);
            taskENTER_CRITICAL(&_slots_mux);
            s->state = SLOT_FREE;
            taskEXIT_CRITICAL(&_slots_mux);
            return false;
        }
        new_buf = tmp;
        new_cap = want;
        s->buf = new_buf;
        s->cap = new_cap;
        ESP_LOGI("CAM_TASK", "Frame slot %d cap = %u bytes", sid, (unsigned)new_cap);
    }

    /* Khung trên wire: [uint32 len][uint32 seq][JPEG]. len = 4 + JPEG (gồm
     * cả seq) để client đọc đúng len byte là trọn khung, không phụ thuộc
     * dò magic; seq tăng dần (bỏ 0) để PC phát hiện frame trùng/cũ sau
     * reconnect và không ghi nhầm vào MP4. */
    uint32_t hdr_len = (uint32_t)fb->len + 4u;
    uint32_t hdr_seq = _frame_seq + 1;
    memcpy(new_buf, &hdr_len, 4);
    memcpy(new_buf + 4, &hdr_seq, 4);
    memcpy(new_buf + FRAME_HDR_BYTES, fb->buf, fb->len);
    s->len = fb->len;

    taskENTER_CRITICAL(&_slots_mux);
    for (int i = 0; i < FRAME_SLOTS; i++) {
        if (i != sid && _slots[i].state == SLOT_READY) {
            _slots[i].state = SLOT_FREE;
            if (_stream_active)
                _frames_dropped++;
        }
    }
    s->seq = ++_frame_seq;
    s->state = SLOT_READY;
    taskEXIT_CRITICAL(&_slots_mux);

    if (replaced_ready && _stream_active)
        _frames_dropped++;
    app_heartbeat();
    (*cnt)++;
    return true;
}

// ==================== [TASK CHỤP ẢNH ĐỘC LẬP - CHẠY TẠI CORE 0] ====================
void camera_capture_individual_task(void *pvParameters)
{
    esp_video_capture_t cap = {0};

    while (!camera_init(&cap)) {
        ESP_LOGE("CAM_TASK", "Khoi tao camera that bai - thu lai sau 5 giay (mang van chay)");
        vTaskDelay(pdMS_TO_TICKS(5000));
    }

    camera_fb_t *fb = NULL;
    ESP_LOGI("CAM_TASK", "Individual Capture Task start working at Core 0.");
    TickType_t latest_time = xTaskGetTickCount();
    TickType_t live_tick   = latest_time;
    TickType_t frame_tick  = xTaskGetTickCount();
    TickType_t last_ok_tick = xTaskGetTickCount();

    uint32_t cnt = 0;
    uint32_t raw_cnt = 0;
    uint32_t read_fail = 0;
    cam_config_t pending;
    while (1)
    {
        // 0. Có cấu hình mới từ kênh TCP? Áp dụng ngay tại đây để mọi truy cập
        //    SCCB/_sensor đều nằm trong task capture (không tranh chấp với task mạng)
        if (capture_apply_pending(&cap, &pending, &frame_tick, &last_ok_tick))
            continue;

        // 0b. Đổi chế độ chờ/hoạt động -> reset mốc nhịp để phản ứng ngay
        if (_stream_changed)
        {
            _stream_changed = false;
            frame_tick = xTaskGetTickCount();
        }

        // 1. Chờ và lấy khung hình từ DMA hoán đổi tự động
        if (video_capture_read(&cap, &fb))
        {
            read_fail = 0;
            raw_cnt++;
            last_ok_tick = xTaskGetTickCount();

            /* 1.0 Bỏ frame warm-up sau init/re-init: DMA/JPEG có thể trả frame
             *     lệch dòng (nhiễu ngang) nhưng vẫn có SOI/EOI nên kiểm tra
             *     marker không đủ. Không publish các frame này lên client. */
            if (_warmup_frames > 0)
            {
                ESP_LOGI("CAM_TASK", "Bo frame warm-up sau init (%d con lai, len=%u)",
                         _warmup_frames - 1, (unsigned)fb->len);
                _warmup_frames--;
                video_capture_release_frame(&cap, fb);
                fb = NULL;
                continue;
            }

            // 1.1 Frame phải bắt đầu SOI (FF D8) và kết thúc EOI (FF D9).
            //     Ngay sau khi đổi framesize/JPEG quality, driver có thể trả
            //     buffer chưa kịp mã hoá / bị cắt cụt -> không gửi lên client.
            if (fb->len < 4 || fb->buf[0] != 0xFF || fb->buf[1] != 0xD8 ||
                fb->buf[fb->len - 2] != 0xFF || fb->buf[fb->len - 1] != 0xD9)
            {
                _stats.invalid++;
                ESP_LOGW("CAM_TASK", "Frame thieu SOI/EOI (%u byte), bo", (unsigned)fb->len);
                video_capture_release_frame(&cap, fb);
                fb = NULL;
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }

            /* 2. Chép JPEG đúng MỘT lần vào slot PSRAM rồi công bố. */
            capture_publish_frame(fb, &cnt);

            _stats.frames++;
            _stats.last_len = (uint32_t)fb->len;

            video_capture_release_frame(&cap, fb);
            fb = NULL;

            // 3. Nhịp chạy: có client -> đúng FPS trên UI, không client ->
            //    1 fps. xTaskDelayUntil tự bỏ qua nếu capture đã chậm hơn nhịp này.
            capture_wait_for_pacing(&frame_tick);
        }
        else
        {
            const uint32_t no_frame_ms =
                pdTICKS_TO_MS(xTaskGetTickCount() - last_ok_tick);
            /* Chỉ log lần đầu và mỗi 10 lần để UART không bị ngập (log chậm
             * cũng có thể làm lệch nhịp các task khác). */
            if (read_fail == 0 || (read_fail % 10) == 9)
                ESP_LOGE(TAG, "DMA error can not retrieve a frame (%lu ms khong co frame)",
                         (unsigned long)no_frame_ms);
            read_fail++;

            /* Camera "im lặng" quá lâu -> deinit + init lại ngay trong task này
             * (task duy nhất chạm _sensor nên an toàn). fb_get() chỉ timeout sau
             * 4 s không có frame hợp lệ, nên ngưỡng 4 s = vừa đủ một lần chờ:
             * khôi phục trong ~4-6 s thay vì 2 phút như trước (30 lần × 4 s).
             * Đây là lưới an toàn cho mọi kiểu treo DMA/PLL mà driver không tự
             * phục hồi được (NO-DATA, mất đồng bộ sau khi đổi cấu hình...). */
            if (no_frame_ms >= 4000)
            {
                read_fail = 0;
                ESP_LOGW("CAM_TASK", "Khong co frame %lu ms - khoi tao lai camera",
                         (unsigned long)no_frame_ms);
                video_capture_close(&cap);
                slots_drop_ready();
                while (!camera_init(&cap))
                {
                    ESP_LOGE("CAM_TASK", "Khoi tao lai camera that bai - thu lai sau 5 giay");
                    vTaskDelay(pdMS_TO_TICKS(5000));
                }
                last_ok_tick = xTaskGetTickCount();
                frame_tick = last_ok_tick;
                continue;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }

        // 4. Cập nhật số liệu chẩn đoán.
        //    - Mỗi ~1 s: đọc lại exposure/gain/COM8/bit DSP + bộ nhớ để STAT
        //      phản ánh ngay cấu hình vừa áp dụng (trước đây đợi tới 10 s).
        //    - Mỗi 10 s: chốt FPS và log chi tiết một dòng.
        uint32_t live_ms = pdTICKS_TO_MS(xTaskGetTickCount() - live_tick);
        if (live_ms >= 1000)
        {
            live_tick = xTaskGetTickCount();
            if (_sensor != NULL)
                ov2640_refresh_live_stats(_sensor);
            _stats.heap_free  = esp_get_free_heap_size();
            _stats.heap_min   = esp_get_minimum_free_heap_size();
            _stats.int_heap_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
            _stats.psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
        }

        uint32_t elapsed = pdTICKS_TO_MS(xTaskGetTickCount() - latest_time);
        if (elapsed >= 10000)
        {
            latest_time = xTaskGetTickCount();
            _stats.fps_x10 = (uint32_t)(cnt * 10000ULL / elapsed);

            uint32_t raw_fps_x10 = (uint32_t)(raw_cnt * 10000ULL / elapsed);
            raw_cnt = 0;
            ESP_LOGI(TAG, "Capture %u.%u frame/s, len %u, exp %d, gain %d, heap %u, drop %u, cap %u.%u",
                     (unsigned)(_stats.fps_x10 / 10), (unsigned)(_stats.fps_x10 % 10),
                     (unsigned)_stats.last_len,
                     _stats.exposure, _stats.gain, (unsigned)_stats.heap_free,
                     (unsigned)_frames_dropped,
                     (unsigned)(raw_fps_x10 / 10), (unsigned)(raw_fps_x10 % 10));
            if (_sensor != NULL)
            {
                int r03 = _sensor->get_reg(_sensor, 0x0103, 0xFF);
                int r0f = _sensor->get_reg(_sensor, 0x010F, 0xFF);
                int r11 = _sensor->get_reg(_sensor, 0x0111, 0xFF);
                int r2d = _sensor->get_reg(_sensor, 0x012D, 0xFF);
                int r2e = _sensor->get_reg(_sensor, 0x012E, 0xFF);
                int r46 = _sensor->get_reg(_sensor, 0x0146, 0xFF);
                int r47 = _sensor->get_reg(_sensor, 0x0147, 0xFF);
                int r00 = _sensor->get_reg(_sensor, 0x0100, 0xFF);
                int r45 = _sensor->get_reg(_sensor, 0x0145, 0xFF);
                int r10 = _sensor->get_reg(_sensor, 0x0110, 0xFF);
                int r04 = _sensor->get_reg(_sensor, 0x0104, 0xFF);
                ESP_LOGI(TAG, "REG: COM1=%02X REG0F=%02X CLKRC=%02X EXL=%d DUM=%d G=%02X SH=%d/%d/%d",
                         r03 & 0xFF, r0f & 0xFF, r11 & 0xFF,
                         ((r2e & 0xFF) << 8) | (r2d & 0xFF),
                         ((r47 & 0xFF) << 8) | (r46 & 0xFF),
                         r00 & 0xFF, r45 & 0xFF, r10 & 0xFF, r04 & 0xFF);
            }
            cnt = 0;
        }
    }
}
