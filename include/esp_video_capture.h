#ifndef ESP_VIDEO_CAPTURE_H
#define ESP_VIDEO_CAPTURE_H

#include <string.h>
#include <sys/param.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "esp_system.h"
#include "esp_camera.h"

// ----- ĐỊNH NGHĨA CHÂN SỐ CHO BO MẠCH ESP32-S3-CAM (camera OV2640) -----
// Pinout chuẩn board ESP32-S3 CAM (giống ESP32-S3-EYE): camera OV2640
// nối trực tiếp, không có chân PWDN/RESET riêng.
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     15
#define SIOD_GPIO_NUM      4
#define SIOC_GPIO_NUM      5
#define Y9_GPIO_NUM       16   // D7
#define Y8_GPIO_NUM       17   // D6
#define Y7_GPIO_NUM       18   // D5
#define Y6_GPIO_NUM       12   // D4
#define Y5_GPIO_NUM       10   // D3
#define Y4_GPIO_NUM        8   // D2
#define Y3_GPIO_NUM        9   // D1
#define Y2_GPIO_NUM       11   // D0
#define VSYNC_GPIO_NUM     6
#define HREF_GPIO_NUM      7
#define PCLK_GPIO_NUM     13

#define FRAME_READY_BIT    BIT0

// Định nghĩa cấu trúc đối tượng VideoCapture
typedef struct {
    bool is_opened;
    camera_config_t config;
} esp_video_capture_t;

/* ============================================================================
 * CẤU HÌNH CAMERA CÓ THỂ CHỈNH TỪ XA (TCP control channel, lệnh "CFG k=v ...")
 * Mọi trường đều là int để có thể duyệt bảng key -> offset một cách tổng quát.
 * ========================================================================== */
typedef struct {
    int brightness;      // -2 .. 2
    int contrast;        // -2 .. 2
    int saturation;      // -2 .. 2
    int sharpness;       // -2 .. 2
    int ae_level;        // -2 .. 2
    int denoise;         //  0 .. 8
    int quality;         //  0 .. 63  (số càng nhỏ JPEG càng nét / càng nặng)
    int framesize;       //  0 .. 13  (framesize_t, xem bảng FRAMESIZE_*)
    int gainceiling;     //  0 .. 6   (gainceiling_t: 2X .. 128X)
    int wb_mode;         //  0 .. 4   (0 auto, 1 nắng, 2 mây, 3 văn phòng, 4 đèn)
    int awb;             //  0 = advanced (quality-first), 1 = simple AWB
    int effect;          //  0 .. 6   (0 none, 1 âm bản, 2 trắng đen, ...)
    int hmirror;         //  0 / 1
    int vflip;           //  0 / 1
    int aec;             //  1 = auto exposure, 0 = thủ công (dùng aec_value)
    int agc;             //  1 = auto gain,     0 = thủ công (dùng agc_gain)
    int aec_value;       //  0 .. 1200 (chỉ có hiệu lực khi aec = 0)
    int agc_gain;        //  0 .. 30   (chỉ có hiệu lực khi agc = 0)
    int bpc;             //  0 / 1  black pixel correction
    int wpc;             //  0 / 1  white pixel correction
    int lenc;            //  0 / 1  lens shading correction
    int raw_gma;         //  0 / 1  gamma RAW
    int aec2;            //  0 / 1  alternate DSP AEC mode (OV2640 CTRL0 bit6 via set_aec2)
    /* Experimental OV2640 low-light timing (app note 4.2 + 14):
     * clkdiv 0..7 -> CLK = XVCLK*2/(clkdiv+1); night 0=off, 1..3 = dummy-frame
     * control COM1[7:6] = 01/10/11 (allow 1/3/7 dummy frames). Mac dinh 1:
     * auto frame rate + extra lines giup giam gain/nhieu khi thieu sang. */
    int clkdiv;
    int night;
    /* OV2640 banding filter (COM8 bit5) + REG0C:
     * 0 = off; 1 = auto 50/60Hz (REG0C=0x3A), removes AC light banding. */
    int banding;
    /* XCLK (LEDC) đo bằng MHz (8..20, mặc định 8) và bội nội bộ 2x (CLKRC
     * bit7, 0/1). Xung cảm biến = xclk_mhz * (clk2x?2:1) phải <= 24 MHz.
     * Đo live: FPS OV2640 tỉ lệ thuận với xung cảm biến (16MHz -> 11fps,
     * 8MHz -> 5.75fps); đặt 12MHz x 2 = 24MHz -> ~15fps (UXGA). */
    int xclk_mhz;
    int clk2x;
    /* OV2640 DVP PCLK divider (DSP R_DVP_SP = 0xD3, bits[6:0], auto bit7=0).
     * 0 = boost mode: firmware selects a fast divider automatically (4 for
     * HD/UXGA mode, 4 otherwise) so JPEG/DVP readout is not limited to the
     * driver default (pclk_div=12 -> ~10 fps). 1..63 = ghi thang vao 0xD3. */
    int pclk_div;
    /* 1 .. 30: tốc độ GỬI frame (nhịp capture khi có client).
     * OV2640 không có thanh ghi trần phơi sáng theo FPS -> STAT báo maxexp=0. */
    int fps;
    /* Crop tuyệt đối trên khung RAW (áp trên cửa sổ DSP OV2640 ở ESP32):
     * Left < Right, Bottom < Top, Bottom/Top tính từ đáy; mỗi cạnh trong
     * [0, width-1] / [0, height-1]. Giá trị vượt max bị kẹp; cặp sai thứ tự
     * được sửa (Left>=Right -> Right-1, nếu Right=0 thì Right=1; tương tự
     * Bottom/Top). Cả 4 = 0 coi như full khung. Mặc định (HD 1280x720):
     * Left=0, Right=1279, Bottom=180, Top=420. Firmware đặt cửa sổ RAW +
     * output JPEG nhỏ hơn trên cảm biến (output thực bội 16x8, tối thiểu
     * 96x96); PC chỉ xoay + contain-scale. */
    int crop_left;
    int crop_right;
    int crop_top;
    int crop_bottom;
} cam_config_t;

// Giá trị mặc định ban đầu (gọi 1 lần trong app_main trước khi tạo task)
void camera_config_defaults(void);

// Lấy bản copy cấu hình hiện tại (thread-safe)
void camera_config_get(cam_config_t *dst);

// Ghi cấu hình mới + đánh dấu "dirty"; task capture sẽ tự áp dụng vào sensor
void camera_config_set(const cam_config_t *src);

// Task capture gọi hàm này mỗi vòng lặp: trả về true nếu có cấu hình mới cần áp dụng
bool camera_config_take_pending(cam_config_t *dst);

/* Số liệu đo được ở task capture (dùng cho lệnh "STAT" của kênh điều khiển).
 * Cho biết thời gian phơi sáng thật của cảm biến: khi trời tối, AEC tự tăng
 * exposure lên hàng trăm ms -> FPS tụt mạnh dù mạng vẫn nhanh. */
typedef struct {
    uint32_t frames;      // tổng số frame đã capture từ lúc boot
    uint32_t invalid;     // số frame bị bỏ vì không có marker JPEG SOI (0xFFD8)
    uint32_t fps_x10;     // fps capture đo trong cửa sổ 10 giây gần nhất, nhân 10
    uint32_t last_len;    // kích thước JPEG của frame gần nhất (byte)
    int      exposure;    // exposure đọc từ REG45/AEC/REG04 (0..1200)
    int      aec_max;     // trần phơi sáng (OV2640 không có thanh ghi này -> 0)
    int      gain;        // gain thô từ GAIN (0x00 bank sensor)
    int      ae_manual;   // byte COM8 (0x13 bank sensor): bit0 AEC auto, bit2 AGC auto
    int      aec;         // read-back COM8 bit0 (1 = auto exposure)
    int      agc;         // read-back COM8 bit2 (1 = auto gain)
    int      awb_simple;  // read-back DSP 0xC7 bit4 (1 = simple AWB)
    int      bpc;         // read-back DSP CTRL3 bit7
    int      wpc;         // read-back DSP CTRL3 bit6
    int      lenc;        // read-back DSP CTRL1 bit1
    int      raw_gma;     // read-back DSP CTRL1 bit5
    int      pclk_div;    // R_DVP_SP (0xD3) đã ghi (bits[6:0], auto bit7=0)
    int      xclk_mhz;    // XCLK hiện tại (MHz)
    int      clk2x;       // CLKRC bit7 (1 = internal 2x)
    int      sharp;       // mức DSP 0x93[4:0] đã ghi (0x93 không đọc lại đúng)
    int      hmirror;     // read-back REG04 bit7
    int      vflip;       // read-back REG04 bit6
    int      out_w;       // chiều rộng khung đang áp dụng (sau khi kẹp tỉ lệ)
    int      out_h;       // chiều cao khung đang áp dụng
    uint32_t heap_free;
    uint32_t heap_min;
    uint32_t int_heap_free;
    uint32_t psram_free;
} cam_stats_t;

void camera_stats_get(cam_stats_t *dst);

/* ============================================================================
 * HÀNG ĐỢI FRAME KHÔNG COPY (zero-copy publish)
 *
 * Task capture chép JPEG đúng MỘT lần vào slot PSRAM và ghi luôn header
 * [uint32 len] ở 4 byte đầu. Task mạng chỉ nhận con trỏ tới slot và gửi thẳng
 * bằng send_all() — không còn lần memcpy thứ hai như thiết kế cũ.
 *
 *   camera_frame_acquire(&ref, last_seq) -> true: giữ slot (không bị ghi đè)
 *   send_all(sock, ref.data, ref.total)
 *   camera_frame_release(&ref)           -> trả slot cho capture
 *
 * Nếu link chậm, capture bỏ frame mới (không có slot trống) thay vì chặn
 * DMA/cảm biến — link yếu không làm treo pipeline.
 * ========================================================================== */
#define FRAME_HDR_BYTES 8   // [uint32 len][uint32 seq] trước JPEG

typedef struct {
    uint8_t *data;     // [4 byte len][4 byte seq][JPEG] — gửi trực tiếp được
    size_t   total;    // 8 + JPEG length
    uint32_t seq;      // số thứ tự frame (dùng để bỏ frame cũ)
} cam_frame_ref_t;

bool camera_frame_acquire(cam_frame_ref_t *out, uint32_t last_seq);
void camera_frame_release(cam_frame_ref_t *ref);

/* Báo cho task capture biết có client đang xem hay không:
 *   active = true  -> chạy đúng FPS đặt trên UI
 *   active = false -> chạy 1 fps (tiết kiệm điện, giảm nóng cảm biến) */
void camera_set_stream_active(bool active);
bool camera_stream_active(void);

/* Camera đã khởi tạo thành công chưa. Task capture tự thử lại mỗi 5 giây nếu
 * lỗi, nên mạng/UI vẫn chạy bình thường khi camera hỏng hoặc chưa cắm. */
bool camera_is_ready(void);

/* Trạng thái sức khoẻ camera: +1 = init OK, -1 = đang lỗi/chưa init.
 * Task mạng so sánh liên tục và đẩy "EVT cam=ok|fail" xuống PC khi đổi. */
int camera_health(void);

// Khai báo các hàm tương tác chuẩn VideoCapture
bool video_capture_is_opened(esp_video_capture_t* cap);
bool video_capture_read(esp_video_capture_t* cap, camera_fb_t** frame);
void video_capture_release_frame(esp_video_capture_t* cap, camera_fb_t* frame);
void video_capture_close(esp_video_capture_t* cap);

bool camera_init(esp_video_capture_t* cap);
void camera_capture_individual_task(void *pvParameters) ;

#endif // ESP_VIDEO_CAPTURE_H