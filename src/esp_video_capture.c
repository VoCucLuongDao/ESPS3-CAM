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
 * - Link chậm: không còn slot FREE -> bỏ frame mới (đếm vào _frames_dropped),
 *   DMA/cảm biến vẫn chạy đều thay vì treo cả pipeline.
 * ======================================================================== */
#define FRAME_SLOTS 2

typedef enum { SLOT_FREE = 0, SLOT_FILLING, SLOT_READY, SLOT_SENDING } slot_state_t;

typedef struct {
    uint8_t      *buf;     // [4 byte len][JPEG]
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
        out->total = _slots[best].len + 4;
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
static void ov2640_apply_xclk_2x(sensor_t *s)
{
    if (s == NULL) return;
    int before = s->get_reg(s, 0x0111, 0xFF);
    s->set_reg(s, 0x0111, 0x80, 0x80);
    int after = s->get_reg(s, 0x0111, 0xFF);

    s->set_reg(s, 0x014F, 0xFF, 0x7D);  /* BD50 - 50Hz, 16 MHz */
    s->set_reg(s, 0x0150, 0xFF, 0x68);  /* BD60 - 60Hz, 16 MHz */
    (void)before;

    int bd50 = s->get_reg(s, 0x014F, 0xFF);
    int bd60 = s->get_reg(s, 0x0150, 0xFF);
    ESP_LOGI(TAG, "OV2640 XCLK2x CLKRC=0x%02X BD50=0x%02X BD60=0x%02X",
             (unsigned)(after & 0xFF), (unsigned)bd50, (unsigned)bd60);
}

static void ov2640_apply_banding(sensor_t *s, int banding)
{
    if (s == NULL) return;
    if (banding) {
        /* App note §5.4: COM8 bit5=1 + REG0C=0x3A auto 50/60Hz detect. */
        s->set_reg(s, 0x0113, 0x20, 0x20);
        s->set_reg(s, 0x010C, 0xFF, 0x3A);
    } else {
        s->set_reg(s, 0x0113, 0x20, 0x00);
    }
    int c8 = s->get_reg(s, 0x0113, 0xFF);
    int r0c = s->get_reg(s, 0x010C, 0xFF);
    ESP_LOGI(TAG, "OV2640 banding %s: COM8=0x%02X REG0C=0x%02X",
             banding ? "ON(auto 50/60Hz)" : "OFF",
             (unsigned)(c8 & 0xFF), (unsigned)(r0c & 0xFF));
}

/* Low-light timing per OV2640 datasheet/app note 4.2/14.1:
 * CLKRC[7]=1 (internal 2x), CLKRC[5:0]=clkdiv divides sensor clock.
 * COM1 (0x03 bank1) bits[7:6]: dummy frame control 00=off, 01=1, 10=3, 11=7.
 * REG 0x0F (bank1) = 0x4B enables auto-frame-rate night mode (app note). */
static void ov2640_apply_timing(sensor_t *s, int clkdiv, int night)
{
    if (s == NULL) return;
    if (clkdiv < 0) clkdiv = 0;
    if (clkdiv > 7) clkdiv = 7;
    if (night < 0) night = 0;
    if (night > 3) night = 3;
    uint8_t clkrc = (uint8_t)(0x80 | (clkdiv & 0x07));
    s->set_reg(s, 0x0111, 0xFF, clkrc);
    int com1 = s->get_reg(s, 0x0103, 0xFF);
    if (com1 < 0) com1 = 0x0F;
    int com1_new = (com1 & 0x3F) | ((night & 0x03) << 6);
    s->set_reg(s, 0x0103, 0xFF, com1_new);
    s->set_reg(s, 0x010F, 0xFF, night ? 0x4B : 0x00);
    /* App note §14.2.1/14.6: extra lines (0x2D/0x2E) are auto-adjusted when
     * night mode is on, but the sensor does not clear them when night mode is
     * turned off. A stale EXL (1248..3744) then overexposes every bright
     * frame. Clear explicitly on every timing change. */
    s->set_reg(s, 0x012D, 0xFF, 0x00);
    s->set_reg(s, 0x012E, 0xFF, 0x00);
    int exl = ((s->get_reg(s, 0x012E, 0xFF) & 0xFF) << 8) |
              (s->get_reg(s, 0x012D, 0xFF) & 0xFF);
    ESP_LOGI(TAG, "OV2640 timing: CLKRC=0x%02X COM1=0x%02X REG0F=0x%02X EXL=%d",
             (unsigned)clkrc, (unsigned)(s->get_reg(s, 0x0103, 0xFF) & 0xFF),
             (unsigned)(s->get_reg(s, 0x010F, 0xFF) & 0xFF), exl);
}

/* OV2640 driver để trống set_sharpness() (trả -1) nhưng DSP có bộ làm nét
 * thật ở 2 thanh ghi undocumented 0x92/0x93 (bank DSP). Bảng mức của cảm
 * biến (7 mức -3..+3) dùng 5 bit thấp của 0x93:
 *   -3 -> 0x00, -2 -> 0x01, -1 -> 0x02, 0 -> 0x04,
 *   +1 -> 0x08, +2 -> 0x10, +3 -> 0x1F.
 * Slider -2..+2 ánh xạ -2..+2 -> 0x01/0x02/0x04/0x08/0x10; bit5 của 0x93
 * được xoá để tắt auto sharpness và bit0 của 0x92 bật khối làm nét. */
static void ov2640_apply_sharpness(sensor_t *s, int level)
{
    if (s == NULL) return;
    static const uint8_t k_dsp[5] = {0x01, 0x02, 0x04, 0x08, 0x10};
    int idx = level + 2;
    if (idx < 0) idx = 0;
    if (idx > 4) idx = 4;
    uint8_t bits = k_dsp[idx];
    /* Theo cach driver OV2640 chuan (giong AI-on-the-edge): 0x93 giu cac bit
     * dieu khien khac, chi xoa bit5 (manual sharpness) va ghi 5 bit muc net.
     * Ghi thang ca byte lam mat bit dieu khien -> phan cung tu ghi de lai. */
    s->set_reg(s, 0x0092, 0xFF, 0x01);       /* DSP: bat khoi lam net */
    s->set_reg(s, 0x0093, 0x20, 0x00);       /* manual (bit5=0) */
    s->set_reg(s, 0x0093, 0x1F, bits);       /* muc net [4:0] */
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

/* Forward declaration: clamp_int được dùng trong ov2640_apply_sde (line ~276)
 * nhưng định nghĩa ở sau (static int clamp_int...). Cần khai báo trước. */
static int clamp_int(int v, int lo, int hi);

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
        { 0x00C2, "CTRL0 (DSP AEC mode)" },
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
    c->fps         = clamp_int(c->fps, 1, 30);
    /* Cửa sổ RAW: giới hạn theo ĐÚNG kích thước khung ra để tổng 2 cạnh đối
     * diện không bao giờ chạm/vượt resolution (nếu không DSP phải phóng quá
     * nhiều, ảnh vỡ và kích thước JPEG lệch với driver). */
    int fs = (c->framesize >= 0 && c->framesize < FRAMESIZE_INVALID)
             ? c->framesize : FRAMESIZE_XGA;
    /* Không giới hạn một nửa resolution nữa (theo yêu cầu): mỗi cạnh crop
     * có thể đến full resolution. Cửa sổ RAW còn lại được DSP phóng to
     * đúng bằng resolution output; crop đến mức cửa sổ RAW = 0 px thì ảnh
     * sẽ degenerate (không pixel nào còn lại) — người dùng tự chịu
     * trách nhiệm giá trị. */
    int max_lr = resolution[fs].width;
    int max_tb = resolution[fs].height;
    if (max_lr < 0) max_lr = 0;
    if (max_tb < 0) max_tb = 0;
    c->crop_left   = clamp_int(c->crop_left, 0, max_lr);
    c->crop_right  = clamp_int(c->crop_right, 0, max_lr);
    c->crop_top    = clamp_int(c->crop_top, 0, max_tb);
    c->crop_bottom = clamp_int(c->crop_bottom, 0, max_tb);
}

void camera_config_defaults(void)
{
    if (_cfg_mutex == NULL)
        _cfg_mutex = xSemaphoreCreateMutex();

    cam_config_t d = {
        .brightness   = 0,              // 0 = neutral (app note §11.3: +2 lam anh bi suong/mo)
        .contrast     = 0,              // 0 = neutral (app note §11.4: +2 mat dai dong)
        .saturation   = 0,              // 0 = neutral (app note §11.2: +2 tang chroma noise)
        .sharpness    = 0,              // 0 = manual neutral; +2 lam net ca nhieu hat
        .ae_level     = 2,              // AE target +2: uu tien anh sang trong phong toi
        .denoise      = 0,              // OV2640 khong ho tro denoise o cap sensor (PC filter xu ly)
        .quality      = 8,              // HD: ~58 KB/frame o q8, chi tiet tot (q6 nang ~76 KB, FPS giam)
        .framesize    = FRAMESIZE_HD,   // 1280x720 HD: uu tien chat luong anh
        .gainceiling  = 2,              // COM9[7:5]=2 -> 8x (driver default, khop app note §14.4);
                                        //   gc=6 (128x) gay nhieu ngang mau xanh/tim trong phong toi
        .wb_mode      = 0,              // auto white balance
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
        .night        = 0,
        .banding      = 1,              // bat banding filter auto 50/60Hz (app note §5)
        .fps          = 20,
        .crop_left    = 0,
        .crop_right   = 0,
        .crop_top     = 0,
        .crop_bottom  = 0,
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

/* ================= CỬA SỔ RAW TRÊN CẢM BIẾN (DIGITAL ZOOM) =================
 * OV2640 có sẵn khối DSP: HSIZE/VSIZE = vùng đọc trên cảm biến, XOFF/YOFF =
 * điểm bắt đầu, ZMOW/ZMOH = kích thước ảnh ra. Driver đặt cửa sổ này lúc
 * set_framesize(); ta chỉ THU NHỎ cửa sổ (cắt viền) rồi để DSP phóng phần còn
 * lại đúng bằng resolution -> ảnh "zoom" mà kích thước/độ phân giải không đổi.
 * Chỉ ghi thanh ghi cửa sổ (không đổi PLL/PCLK) nên áp dụng được khi đang
 * stream, không phải init lại camera.
 * ========================================================================== */
typedef struct {
    int w;    /* rộng cửa sổ, đơn vị thanh ghi (1 đơn vị = 4 px) */
    int h;
    int ox;   /* offset trái/trên, cùng đơn vị */
    int oy;
} ov2640_win_t;

/* Cửa sổ GỐC do driver đặt (chưa cắt) — đọc 1 lần sau mỗi lần init để mọi
 * thay đổi crop đều tính từ gốc, không bị cộng dồn qua nhiều lần kéo slider. */
static ov2640_win_t _base_win;
static bool _base_win_valid = false;

static int dsp_get(sensor_t *s, int reg)
{
    return s->get_reg(s, reg, 0xFF);
}

static void dsp_set(sensor_t *s, int reg, int value)
{
    s->set_reg(s, reg, 0xFF, value & 0xFF);
}

static bool ov2640_read_window(sensor_t *s, ov2640_win_t *win)
{
    int hsize = dsp_get(s, 0x51);   /* HSIZE */
    int vsize = dsp_get(s, 0x52);   /* VSIZE */
    int xoff  = dsp_get(s, 0x53);   /* XOFFL */
    int yoff  = dsp_get(s, 0x54);   /* YOFFL */
    int vhyx  = dsp_get(s, 0x55);   /* VHYX  */
    int test  = dsp_get(s, 0x57);   /* TEST  */
    if (hsize < 0 || vsize < 0 || xoff < 0 || yoff < 0 || vhyx < 0 || test < 0)
        return false;
    win->w  = hsize | ((vhyx & 0x08) << 5) | ((test & 0x80) << 2);
    win->h  = vsize | ((vhyx & 0x80) << 1);
    win->ox = xoff  | ((vhyx & 0x07) << 8);
    win->oy = yoff  | ((vhyx & 0x70) << 4);
    return (win->w > 0 && win->h > 0);
}

static void ov2640_write_window(sensor_t *s, const ov2640_win_t *win)
{
    /* Ngắt DSP trong lúc đổi cửa sổ để không lộ 1 frame rách. */
    dsp_set(s, 0x05, 0x01);                                  /* R_BYPASS */
    dsp_set(s, 0x51, win->w & 0xFF);
    dsp_set(s, 0x52, win->h & 0xFF);
    dsp_set(s, 0x53, win->ox & 0xFF);
    dsp_set(s, 0x54, win->oy & 0xFF);
    dsp_set(s, 0x55, ((win->h >> 1) & 0x80) | ((win->oy >> 4) & 0x70) |
                     ((win->w >> 5) & 0x08) | ((win->ox >> 8) & 0x07));
    dsp_set(s, 0x57, (win->w >> 2) & 0x80);
    dsp_set(s, 0x05, 0x00);                                  /* bật lại DSP */
}

static void ov2640_apply_crop(sensor_t *s, const cam_config_t *c,
                              int out_w, int out_h, bool refresh_base)
{
    if (s == NULL || c == NULL || out_w <= 0 || out_h <= 0)
        return;

    if (refresh_base || !_base_win_valid) {
        if (!ov2640_read_window(s, &_base_win)) {
            ESP_LOGW(TAG, "Khong doc duoc cua so cam bien, bo qua crop");
            return;
        }
        _base_win_valid = true;
        ESP_LOGI(TAG, "Base window %dx%d @ (%d,%d) (don vi 4 px)",
                 _base_win.w * 4, _base_win.h * 4,
                 _base_win.ox * 4, _base_win.oy * 4);
    }

    int left   = clamp_int(c->crop_left, 0, out_w);
    int right  = clamp_int(c->crop_right, 0, out_w);
    int top    = clamp_int(c->crop_top, 0, out_h);
    int bottom = clamp_int(c->crop_bottom, 0, out_h);

    if (left == 0 && right == 0 && top == 0 && bottom == 0) {
        if (refresh_base)
            return;                       /* cửa sổ gốc vừa được driver đặt */
        ov2640_write_window(s, &_base_win);   /* trả crop về 0 */
        return;
    }

    int keep_w = out_w - left - right;
    int keep_h = out_h - top - bottom;
    if (keep_w < 16) keep_w = 16;
    if (keep_h < 16) keep_h = 16;

    ov2640_win_t win;
    win.w  = (int)((long long)_base_win.w * keep_w / out_w);
    win.h  = (int)((long long)_base_win.h * keep_h / out_h);
    win.ox = _base_win.ox + (int)((long long)_base_win.w * left / out_w);
    win.oy = _base_win.oy + (int)((long long)_base_win.h * top / out_h);
    if (win.w < 1) win.w = 1;
    if (win.h < 1) win.h = 1;

    ov2640_write_window(s, &win);
    ESP_LOGI(TAG, "Crop L%d R%d T%d B%d -> window %dx%d @ (%d,%d), out %dx%d",
             left, right, top, bottom, win.w * 4, win.h * 4,
             win.ox * 4, win.oy * 4, out_w, out_h);
}

static void camera_apply_cfg(sensor_t *s, const cam_config_t *c, bool geometry_done)
{
    if (s == NULL || c == NULL) return;

    /* Bản sao đã kẹp miền: không bao giờ ghi giá trị lạ vào cảm biến */
    cam_config_t safe = *c;
    cam_config_sanitize(&safe);
    c = &safe;

    const cam_config_t *p = _applied_valid ? &_applied_cfg : NULL;
#define CFG_CHANGED(field) (p == NULL || p->field != c->field)

    ESP_LOGI(TAG, "Apply config: fs=%d q=%d b=%d c=%d s=%d ae=%d sh=%d dn=%d gc=%d wb=%d fx=%d hm=%d vf=%d aec=%d agc=%d aec2=%d clkdiv=%d night=%d band=%d fps=%d%s",
             c->framesize, c->quality, c->brightness, c->contrast, c->saturation,
             c->ae_level, c->sharpness, c->denoise, c->gainceiling, c->wb_mode,
             c->effect, c->hmirror, c->vflip, c->aec, c->agc, c->aec2, c->clkdiv, c->night, c->banding, c->fps,
             geometry_done ? " (geometry do driver dat luc init)" : "");

    // 1. Kích thước khung hình: theo bảng chuẩn framesize của driver.
    //    Đổi framesize phải áp lại nên đi qua cơ chế re-init của task capture.
    bool geometry_changed = !geometry_done && CFG_CHANGED(framesize);
    if (geometry_changed)
    {
        int fs = (c->framesize >= 0 && c->framesize < FRAMESIZE_INVALID)
                 ? c->framesize : FRAMESIZE_XGA;
        s->set_framesize(s, (framesize_t)fs);
        ov2640_apply_xclk_2x(s);
        ov2640_apply_timing(s, c->clkdiv, c->night);
        _stats.out_w = resolution[fs].width;
        _stats.out_h = resolution[fs].height;
        ESP_LOGI(TAG, "Frame size preset #%d -> %dx%d",
                 fs, _stats.out_w, _stats.out_h);
    }
    else
    {
        /* Kích thước đã do driver đặt lúc init; chỉ đồng bộ số liệu cho STAT. */
        int fs = (c->framesize >= 0 && c->framesize < FRAMESIZE_INVALID)
                 ? c->framesize : FRAMESIZE_XGA;
        _stats.out_w = resolution[fs].width;
        _stats.out_h = resolution[fs].height;
    }

    // 1b. Cửa sổ RAW (crop + DSP tự phóng to đúng resolution).
    bool win_refresh = geometry_done || geometry_changed;
    if (win_refresh || CFG_CHANGED(crop_left) || CFG_CHANGED(crop_right) ||
        CFG_CHANGED(crop_top) || CFG_CHANGED(crop_bottom))
        ov2640_apply_crop(s, c, _stats.out_w, _stats.out_h, win_refresh);

    // 2. Chất lượng nén JPEG (0x4407 bit[5:0])
    if (CFG_CHANGED(quality))
        s->set_quality(s, c->quality);

    // 3. Khoi SDE (brightness/contrast/saturation/special effect) - ghi ca khoi
    //    mot lan vi cac tinh nang dung chung thanh ghi enable 0x00 (app note §11).
    if (CFG_CHANGED(brightness) || CFG_CHANGED(contrast) ||
        CFG_CHANGED(saturation) || CFG_CHANGED(effect))
        ov2640_apply_sde(s, c);
    if (CFG_CHANGED(sharpness))   ov2640_apply_sharpness(s, c->sharpness);
    if (CFG_CHANGED(denoise))     s->set_denoise(s, c->denoise);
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
    if (!c->aec && CFG_CHANGED(aec_value))
        s->set_aec_value(s, c->aec_value);      // 0x3500/0x3501/0x3502
    if (CFG_CHANGED(agc))
        s->set_gain_ctrl(s, c->agc ? 1 : 0);
    if (!c->agc && CFG_CHANGED(agc_gain))
        s->set_agc_gain(s, c->agc_gain);        // 0x350A/0x350B
    if (CFG_CHANGED(aec2))
        s->set_aec2(s, c->aec2);
    if (CFG_CHANGED(banding) || geometry_changed)
        ov2640_apply_banding(s, c->banding);
    if (CFG_CHANGED(clkdiv) || CFG_CHANGED(night) || geometry_changed)
        ov2640_apply_timing(s, c->clkdiv, c->night);

    // 7. Đọc lại toàn bộ thanh ghi chính ra log để kiểm chứng cấu hình
    sensor_log_config(s, c, p == NULL);

    // 8. Tốc độ gửi frame (dùng chung cho task capture và task mạng)
    _fps = (uint8_t)((c->fps > 0 && c->fps <= 30) ? c->fps : 20);

    _applied_cfg = *c;
    _applied_valid = true;
#undef CFG_CHANGED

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
    cap->config.xclk_freq_hz   = 8000000;          // 8 MHz + OV2640 2x: giam nhieu WiFi, sensor van 16 MHz

    // Cấu hình định dạng và nén bằng phần cứng
    cap->config.pixel_format   = PIXFORMAT_JPEG;

    cam_config_t boot_cfg;
    camera_config_get(&boot_cfg);
    cam_config_sanitize(&boot_cfg);
    int boot_fs = (boot_cfg.framesize >= 0 && boot_cfg.framesize < FRAMESIZE_INVALID)
                  ? boot_cfg.framesize
                  : FRAMESIZE_XGA;
    cap->config.frame_size       = (framesize_t)boot_fs;   // driver dựng đúng ngay từ init
    cap->config.jpeg_buffer_size = jpeg_buf_bytes_for(boot_fs);
    cap->config.jpeg_quality     = boot_cfg.quality;  // dùng cùng chất lượng với cấu hình khởi động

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
        ESP_LOGW(TAG, "Init voi buffer JPEG toi da that bai (0x%x) - thu lai XGA", err);
        cap->config.frame_size       = FRAMESIZE_XGA;
        cap->config.jpeg_buffer_size = 0;   // để driver tự tính width*height/5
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
        ov2640_apply_xclk_2x(s);           /* XCLK 8 MHz + internal 2x -> sensor 16 MHz */
        ov2640_apply_banding(s, boot_cfg.banding);
        ov2640_apply_timing(s, boot_cfg.clkdiv, boot_cfg.night);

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
        /* SDE (brightness/contrast/saturation/effect) duoc ghi ca khoi trong
         * ov2640_apply_sde() qua camera_apply_cfg() ben duoi. */
        ov2640_apply_sharpness(s, boot_cfg.sharpness);
        s->set_denoise(s, boot_cfg.denoise);

        vTaskDelay(pdMS_TO_TICKS(1500)); // cho AEC/AGC on dinh sau init

        // 5. ÁP DỤNG CẤU HÌNH TỪ KHO CHUNG (mặc định, có thể chỉnh từ xa qua TCP)
        cam_config_t cfg;
        camera_config_get(&cfg);
        cam_config_sanitize(&cfg);
        /* Nếu esp_camera_init đã dựng đúng framesize chuẩn này thì KHÔNG gọi
         * set_framesize() nữa (tránh đổi PLL/xung giữa lúc DMA đang chạy). */
        bool geometry_done = ((int)cap->config.frame_size == cfg.framesize);
        camera_apply_cfg(s, &cfg, geometry_done);
        camera_config_take_pending(&cfg);   // đã áp dụng xong -> xoá cờ dirty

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
        _base_win_valid = false; // cửa sổ RAW sẽ được đọc lại sau khi init
        ESP_LOGI(TAG, "Đã đóng VideoCapture, giải phóng tài nguyên DMA.");
    }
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
        if (_sensor != NULL && camera_config_take_pending(&pending))
        {
            /* Đổi ĐỘ PHÂN GIẢI (framesize) KHÔNG được gọi set_framesize()
             * giữa lúc đang stream: driver đổi luôn PLL/PCLK, khối JPEG + DMA
             * mất đồng bộ -> NO-SOI hoặc chỉ còn 1 frame cũ rồi đứng (watchdog
             * init lại mãi). Cách đúng: deinit rồi init lại để driver dựng
             * cảm biến + DMA từ đầu ở độ phân giải mới. */
            bool geo_change = _applied_valid &&
                              (pending.framesize != _applied_cfg.framesize);
            if (geo_change)
            {
                ESP_LOGW(TAG, "Doi do phan giai -> khoi tao lai camera (dong bo JPEG/DMA)");
                video_capture_close(&cap);
                /* Bỏ các frame READY còn sót của độ phân giải cũ */
                slots_drop_ready();
                while (!camera_init(&cap))
                {
                    ESP_LOGE(TAG, "Khoi tao lai camera that bai - thu lai sau 5 giay");
                    vTaskDelay(pdMS_TO_TICKS(5000));
                }
                last_ok_tick = xTaskGetTickCount();
                frame_tick   = last_ok_tick;
                continue;
            }

            camera_apply_cfg(_sensor, &pending, false);
            frame_tick = xTaskGetTickCount();
        }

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

            /* 2. Chép JPEG đúng MỘT lần vào slot PSRAM rồi công bố.
             *    Chỉ chép khi còn slot trống: link chậm thì bỏ frame mới,
             *    DMA/cảm biến vẫn chạy đều (không treo pipeline). */
            int sid = -1;
            taskENTER_CRITICAL(&_slots_mux);
            for (int i = 0; i < FRAME_SLOTS; i++) {
                if (_slots[i].state == SLOT_FREE) { sid = i; break; }
            }
            if (sid >= 0)
                _slots[sid].state = SLOT_FILLING;
            taskEXIT_CRITICAL(&_slots_mux);

            if (sid >= 0)
            {
                frame_slot_t *s = &_slots[sid];

                /* Cấp phát/giãn buffer của riêng slot này. Slot đang FILLING nên
                 * task mạng không thể chạm vào -> realloc an toàn ngoài mutex.
                 * Giãn dư 25% + 1 KB: ảnh JPEG lớn lên vài byte mỗi frame, nếu
                 * cấp đúng bằng fb->len thì frame nào cũng realloc (rất tốn). */
                if (fb->len > s->cap)
                {
                    size_t want = fb->len + fb->len / 4 + 1024;
                    uint8_t *tmp = (uint8_t *)heap_caps_realloc(
                        s->buf, want, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                    if (tmp == NULL)
                        tmp = (uint8_t *)heap_caps_realloc(
                            s->buf, want, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
                    if (tmp != NULL)
                    {
                        s->buf = tmp;
                        s->cap = want;
                        ESP_LOGI("CAM_TASK", "Frame slot %d cap = %u bytes",
                                 sid, (unsigned)s->cap);
                    }
                }

                if (s->buf == NULL || fb->len > s->cap)
                {
                    if (_stream_active)
                        _frames_dropped++;
                    ESP_LOGW("CAM_TASK", "No buffer for %u-byte frame, dropped",
                             (unsigned)fb->len);
                    taskENTER_CRITICAL(&_slots_mux);
                    s->state = SLOT_FREE;
                    taskEXIT_CRITICAL(&_slots_mux);
                }
                else
                {
                    /* [uint32 len][JPEG] nằm liền nhau trong PSRAM: task mạng
                     * gửi đúng 1 lần send_all(), không memcpy thêm. */
                    uint32_t hdr = (uint32_t)fb->len;
                    memcpy(s->buf, &hdr, 4);
                    memcpy(s->buf + 4, fb->buf, fb->len);
                    s->len = fb->len;

                    taskENTER_CRITICAL(&_slots_mux);
                    /* Frame READY cũ hơn bị thay thế: client luôn nhận ảnh
                     * mới nhất, không bị tồn frame cũ khi link chậm.
                     * Chỉ đếm là "drop" khi đang có client (không client thì
                     * capture 1 fps và không ai đọc — thay thế là bình thường). */
                    for (int i = 0; i < FRAME_SLOTS; i++) {
                        if (i != sid && _slots[i].state == SLOT_READY) {
                            _slots[i].state = SLOT_FREE;
                            if (_stream_active)
                                _frames_dropped++;
                        }
                    }
                    s->seq   = ++_frame_seq;
                    s->state = SLOT_READY;
                    taskEXIT_CRITICAL(&_slots_mux);

                    app_heartbeat();
                    cnt++;
                }
            }
            else
            {
                if (_stream_active)
                    _frames_dropped++;   // cả 2 slot đang bận (link chậm hơn capture)
            }

            _stats.frames++;
            _stats.last_len = (uint32_t)fb->len;

            video_capture_release_frame(&cap, fb);
            fb = NULL;

            // 3. Nhịp chạy: có client -> đúng FPS trên UI, không có client ->
            //    1 fps. xTaskDelayUntil tự bỏ qua nếu capture đã chậm hơn nhịp này.
            uint32_t fps = _fps ? _fps : 20u;
            if (fps > 30u)
                fps = 30u;
            uint32_t period_ms = _stream_active ? (1000u / fps) : 1000u;
            if (period_ms < 20u)
                period_ms = 20u;

            if (!_stream_active)
            {
                // Chờ theo từng bước 50 ms để phản ứng ngay khi client kết nối
                for (uint32_t waited = 0; waited < period_ms && !_stream_changed; waited += 50)
                    vTaskDelay(pdMS_TO_TICKS(50));
                frame_tick = xTaskGetTickCount();
            }
            else
            {
                xTaskDelayUntil(&frame_tick, pdMS_TO_TICKS(period_ms));
            }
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

        // 4. Cập nhật số liệu chẩn đoán mỗi giây + đọc exposure/gain thật của _sensor
        uint32_t elapsed = pdTICKS_TO_MS(xTaskGetTickCount() - latest_time);
        if (elapsed >= 10000)
        {
            latest_time = xTaskGetTickCount();
            _stats.fps_x10 = (uint32_t)(cnt * 10000ULL / elapsed);

            if (_sensor != NULL)
            {
                _stats.exposure  = ov2640_read_exposure(_sensor);
                _stats.gain      = ov2640_read_gain(_sensor);
                _stats.ae_manual = ov2640_read_aec_manual(_sensor);
            }
            _stats.heap_free  = esp_get_free_heap_size();
            _stats.heap_min   = esp_get_minimum_free_heap_size();
            _stats.psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);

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
