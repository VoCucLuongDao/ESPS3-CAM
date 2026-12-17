# Esp32_camera_server (ESP32-S3-CAM + OV2640)

**ESP32-S3-CAM** (cảm biến **OV2640**) làm **server camera**, PC chạy Python
(`record_new.py`) làm **client + bảng điều khiển** để xem stream và chỉnh thông
số camera theo thời gian thực. Firmware chỉ hỗ trợ OV2640; các driver cảm biến
khác đã bị tắt trong `sdkconfig.esp32s3cam` cho nhẹ và ổn định hơn.

## Kiến trúc & cổng

| Kênh | Chiều | Cổng | Nội dung |
|------|-------|------|----------|
| UDP announce | ESP32 → broadcast | 5006 | `ESP32 <ip> 1557` mỗi 5 s (PC quét để biết IP) |
| UDP discovery | ESP32 ↔ PC | 5559 | ESP32 broadcast `DISCOVER_SERVER`; PC trả `KEY-IP <ip>` (và broadcast `KEY-IP` mỗi ~2 s). ESP32 dùng **IP nguồn** của gói |
| TCP video | PC → ESP32 auth, sau đó ESP32 → PC | 1557 (PC listen) | PC gửi `pass187631\n`; ESP32 trả `AUTH_OK\n` rồi stream `[uint32 len][JPEG]` |
| TCP control | ESP32 → PC kết nối, hai chiều | 1558 (PC listen) | ESP32 gửi `CTRL_HELLO\n`; PC gửi lệnh text `CFG`/`PING`/`STAT`/`RESTART` |

ESP32 giữ kênh control mở suốt phiên video (PC gửi `PING` mỗi ~5 s để phát hiện
kênh chết). Không tự đóng khi im lặng để tránh đua với `PING` gây `CTRL_HELLO`/
reconnect liên tục. Nếu host đóng hoặc socket lỗi, ESP32 thử mở lại cách nhau
tối thiểu 10 s; video vẫn chạy bình thường khi control đóng.

### Lệnh trên kênh control

| Lệnh | Phản hồi | Ý nghĩa |
|------|----------|---------|
| `CFG key=value ...` | `OK` / `ERR invalid` | Đổi thông số camera (có thể chỉ gửi key cần đổi) |
| `PING` | `PONG` | Kiểm tra kênh điều khiển |
| `STAT` | `STAT fps=.. exp=.. ...` | Số liệu chẩn đoán (một dòng) |
| `RESTART` | `OK restart` | Khởi động lại ESP32 |

Dòng `CFG` được kiểm tra chặt: mỗi token phải đúng dạng `key=số nguyên thập
phân`, key phải biết và nằm trong miền cho phép; nếu có **bất kỳ** key/value sai
thì cả dòng bị từ chối (`ERR invalid`), không áp dụng nửa vời. Ngoài ra
`cam_config_sanitize()` kẹp lại lần cuối trước khi ghi thanh ghi.

### Thứ tự khởi động (`src/main.c`)

1. `nvs_flash_init()`.
2. `wifi_init_sta()`: chờ có IP hợp lệ; bật TX power tối đa 20 dBm, băng thông
   20 MHz (`HT20`), tắt WiFi power-save.
3. Tạo `video_stream_task` (trước camera: mạng luôn sẵn sàng, UI báo được lỗi
   camera) và `camera_config_defaults()`.
4. Tạo `camera_capture_individual_task`. Nếu camera lỗi/chưa cắm, task in log
   và thử lại mỗi 5 s; mạng vẫn chạy, `STAT` trả `cam=0`.

## Cấu hình mặc định (đồng bộ firmware + PC)

`camera_config_defaults()` trong `src/esp_video_capture.c` và
`DEFAULTS`/`SLIDERS` trong `record_new.py` + `record_settings.json` dùng cùng
bộ giá trị, **ưu tiên chất lượng ảnh HD (1280x720)** trên board này (chấp nhận
FPS thực thấp hơn khi link yếu):

| Thông số | Mặc định | Miền firmware |
|----------|----------|---------------|
| Brightness / Contrast / Saturation | **2 / 0 / 1** | -2 .. 2 |
| Sharpness / AE level | **1 / 2** | -2 .. 2 |
| Denoise | **0** | 0 .. 8 (OV2640 driver bỏ qua) |
| Gain ceiling | **6** (~128x) | 0 .. 6 |
| JPEG quality | **8** (số lớn = nén mạnh/file nhỏ hơn) | 0 .. 63 |
| Resolution (`framesize`) | **13 = 1280x720 HD** | 0 .. 13 (`FRAMESIZE_HD`) |
| FPS | **20** (nhịp capture; FPS gửi thực do link quyết định) | 1 .. 30 (PC UI kẹp 1 .. 20) |
| Auto exposure / auto gain | **1 / 1** | 0 / 1 |
| AEC/AGC enable | `aec=1`, `agc=1` | 0 / 1 |
| `aec2` (chế độ AEC DSP thay thế) | **0** | 0 / 1 (có trong `CFG`, chưa có trên UI) |
| Manual exposure / gain | 400 / 0 | 0 .. 1200 / 0 .. 30 |
| BPC / WPC / LENC / RAW gamma | **1 / 1 / 0 / 1** | 0 / 1 |
| Mirror / V-flip / WB / Effect | 0 / 0 / 0 (Auto) / 0 (None) | WB 0..4, Effect 0..6 |
| Crop left/right/top/bottom | 0 / 0 / 0 / 0 | mỗi cạnh ≤ nửa cạnh tương ứng − 8 px |

Giới hạn crop được tính theo đúng khung ra: `crop_left/right ≤ w/2 - 8`,
`crop_top/bottom ≤ h/2 - 8`; cắt vùng RAW rồi DSP phóng lại đúng resolution nên
vẫn zoom số mà kích thước JPEG không đổi.

### Bộ lọc ảnh phía PC (chỉ hiển thị, không gửi xuống ESP32)

`record_new.py` mặc định dùng preset **`hd`** cho `CameraLink` + Tkinter
preview (không ảnh hưởng file MP4 đang ghi):

| Preset `hd` | Giá trị |
|---|---|
| PC Brightness / Contrast / Gamma | 0 / 100 % / 100 % |
| PC Denoise (bilateral) / Clarity | 10 / 15 % |
| PC Sharpen | 25 % |
| Local contrast boost (CLAHE) | Tắt (có thể bật tay khi cần) |

Preset `hd` chỉ hiệu chỉnh nhẹ trên frame HD q8 để giữ chi tiết, không tạo
quầng hay khuếch đại hạt (đo trên frame thật: Laplacian variance 77 → 139,
luma giữ ~101.7, noise 0.44 → 0.57). Thứ tự pipeline: cắt viền mép (nếu có) →
bilateral denoise → brightness/contrast → gamma + clarity + sharpen trên kênh L
(LAB) để không lệch màu; CLAHE chỉ chạy khi checkbox được bật. Preset tắt CLAHE
vì clipLimit 2.5 khuếch đại mất màu/nhiễu ô vuông thành quầng loang và hạt thô.
Ngoài preset còn các preset `none`, `clarity`, `sharpen`, `denoise`,
`low-light` (tùy chọn cho cảnh rất tối, nâng sáng mạnh hơn) và chế độ `custom`
khi kéo tay. File `record_settings.json` có `version`; khi nâng lên **3**, file
cũ (v1/v2: XGA/240x240/400x296, q26, low-light/CLAHE cũ) được bỏ qua một lần để
không kéo cấu hình cũ xuống ESP32.

## Cảm biến, XCLK và các ghi đè OV2640

- **XCLK chạy liên tục 8 MHz** qua LEDC do driver `esp_camera_init()` dựng;
  firmware **không gate XCLK theo từng frame** nữa. Gate XCLK từng frame làm
  AEC/AGC không hội tụ được (ảnh tối) và giới hạn capture còn ~1–4 fps.
- **OV2640 nội bộ 2x:** ngay sau init và sau mỗi lần `set_framesize()`,
  `ov2640_apply_xclk_2x()` bật bit7 của `CLKRC (0x0111)` (`0x00 -> 0x80`), nên
  cảm biến chạy **16 MHz** từ XCLK 8 MHz (log boot `OV2640 CLKRC ... -> 0x80`).
- **COM2 (`0x0109`)**: xoá bit[1:0] → DVP output drive 1x (giảm nhiễu).
- **COM8 (`0x0113`)**: xoá bit5 → tắt banding filter (bỏ giới hạn phơi sáng
  10 ms ở chế độ 50 Hz).
- **OV2640 không có thanh ghi trần phơi sáng theo FPS/`0x3A02/0x3A03`**;
  `STAT` luôn báo `maxexp=0`. `exp` đọc từ `REG45/AEC/REG04` (0..1200),
  `gain` đọc từ thanh ghi GAIN thô (`0x00..0xFF`, 255 = tối đa).
- **Sharpness / denoise:** `set_sharpness()`/`set_denoise()` của driver OV2640
  trả `-1` (không hỗ trợ). Firmware tự ghi khối làm nét DSP qua 2 thanh ghi
  `0x0092`/`0x0093`: bật `0x92=0x01`, `0x93` xoá bit5 (manual) và đặt 5 bit
  thấp theo mức `-2..+2` → `0x01/0x02/0x04/0x08/0x10`. Đọc lại `0x92/0x93` chỉ
  trả trạng thái (`0x02/0x05`) nhưng kích thước frame và độ nét thay đổi đơn
  điệu, xác nhận ghi có tác dụng. Mặc định cảm biến `sharpness=+1`; `+2` bị
  quầng/hạt mạnh nên tránh. Denoise cảm biến vẫn không tác dụng — PC bilateral
  đảm nhiệm. Các tham số ISP còn lại (brightness/contrast/saturation/WB/effect/
  BPC/WPC/LENC/RAW gamma) vẫn có tác dụng.

## Hiệu năng thực tế & giới hạn đường truyền

- Thông lượng TCP hiệu dụng trên link 2.4 GHz của board (RSSI đo được
  ~ -68..-72 dBm trong các lần thử HD) đạt khoảng **140–150 KB/s**; RTT nhàn rỗi
  10–40 ms nhưng có thể có gói mất/retransmit gây stall TCP.
- **Mặc định HD 1280x720 (`framesize=13`) + `quality=8` + sharpness cảm biến
  +1:** sau khi AEC ổn định, frame JPEG ~57–59 KB; đo thực 37 frame / 15.6 s =
  **2.31 fps**, median 416.8 ms, `send` ~440 ms, RSSI -72 dBm, `bad=0`, luma
  105.4. Với link ~135–145 KB/s, FPS gần như tỉ lệ nghịch với kích thước frame.
  q8 là mức giữ chi tiết tốt: q6 chỉ nhích Laplacian 77 → 83 và giảm blockiness
  ~13% nhưng frame tăng lên ~76 KB, FPS còn ~1.9; q10/q14 nhỏ và nhanh hơn nhưng
  blockiness tăng rõ. 20 FPS ở HD cần ~0.8–1.4 MB/s nên không khả thi trên link
  này — chấp nhận FPS thấp để giữ ảnh HD rõ chi tiết.
- Nếu cần FPS cao hơn: tăng `quality` (số lớn hơn = file nhỏ hơn) hoặc hạ độ
  phân giải (ví dụ 400x296 `framesize=8` + `quality=26` cho frame ~5–6 KB và
  ~20 fps khi link ổn định), hoặc đặt board gần router / anten ngoài.
- **Không còn adaptive FPS cap**: đã bỏ hoàn toàn cơ chế hạ trần FPS khi link
  chậm (trước đây gây stream giật và làm capture FPS tụt). Thay vào đó hàng đợi
  **2 slot PSRAM zero-copy** luôn gửi frame mới nhất; nếu link chậm thì slot
  `READY` cũ bị thay thế / frame mới bị bỏ (đếm vào `drop`), DMA và cảm biến
  vẫn chạy đều.
- So với cấu hình cũ XGA 1024x768/q13/gain ceiling 3/brightness 0 (chỉ ~0.7 fps,
  luma ~10 trong phòng tối), mặc định HD q8 + brightness/AE +2, gain ceiling 6,
  `raw_gma=1` cho luma ảnh ~105–106 ổn định; preset PC `hd` chỉ tăng nhẹ độ nét
  mà không kéo sáng/CLAHE gây quầng. Trong phòng rất tối, gain/exposure có thể
  chạm trần; muốn sáng hơn nữa có thể dùng preset `low-light` hoặc chiếu thêm đèn.

## Đọc `STAT`

Ví dụ:
`STAT fps=1.7 frames=435 bad=0 len=58278 exp=1247 maxexp=0 gain=8 ae=197 send=440ms fs=13 q=8 gc=6 res=1280x720 cam=1 rssi=-72 txp=80 heap=7574356 min=7563656 psram=7469324 stream=1 crop=0,0,0,0`

| Trường | Ý nghĩa |
|---|---|
| `fps` | Số frame capture **được đưa vào slot** trong cửa sổ 10 s gần nhất (nhân 10). Khi link stall làm đầy cả 2 slot, frame bị bỏ nên giá trị này giảm dù cảm biến vẫn ~20 fps. |
| `frames` / `bad` | Tổng frame capture từ lúc boot / số frame bị bỏ vì thiếu SOI (`0xFFD8`) |
| `len` | Kích thước JPEG frame gần nhất (byte) |
| `exp` / `maxexp` | Exposure hiện tại / trần exposure (OV2640 luôn `0`) |
| `gain` | Gain thô (`255` = max) |
| `ae` | Byte `COM8` (`0xC5` khi auto AEC/AGC) |
| `send` | Thời gian `send_all()` của frame gần nhất (ms) |
| `fs` / `q` / `gc` | framesize / quality / gain ceiling đang cấu hình |
| `res` | Kích thước khung thực tế đang áp dụng |
| `cam` | 1 = camera đã init, 0 = lỗi/chưa cắm (đang retry mỗi 5 s) |
| `rssi` / `txp` | RSSI WiFi (dBm) / công suất phát (0.25 dBm; `80` = 20 dBm) |
| `heap` / `min` / `psram` | RAM trống hiện tại / thấp nhất / PSRAM trống |
| `stream` | 1 = đang có client, 0 = chế độ chờ 1 fps |
| `crop` | `left,right,top,bottom` hiện tại |

## Chạy / nạp firmware

```bash
# Nạp firmware (platformio, board esp32-s3-devkitc-1, flash 16MB, OPI PSRAM)
pio run -e esp32s3cam -t upload

# Chạy client trên PC (cùng mạng 2.4 GHz với ESP32)
python record_new.py
```

Cửa sổ Tkinter chứa toàn bộ điều khiển. **Show video** mở cửa sổ OpenCV; `q`
trong cửa sổ video hoặc đóng bảng điều khiển để thoát. Thay đổi slider được gửi
tự động sau ~0.15 s (gộp các thay đổi, cách nhau tối thiểu 1 s). **Defaults**
khôi phục cấu hình mặc định; **Read status** gửi `STAT`; **Restart ESP32** gửi
`RESTART`. Thông số được lưu tự động vào `record_settings.json`
(`ESP32CAM_SETTINGS_FILE` để đổi đường dẫn); xoá file để về mặc định.

### Ghi MP4

Nút **Record MP4** lưu stream **không qua bộ lọc PC** vào thư mục `RECORD_DIR`
(mặc định `D:\Book`, đổi bằng `ESP32CAM_RECORD_DIR`). File chia đoạn 5 phút
(`RECORD_SEGMENT_SECONDS = 300`, đặt 0 để tắt); tên
`esp32cam_YYYYmmdd_HHMMSS_mmm.mp4`, đoạn sau thêm `_p2`, `_p3`... Codec lần
lượt `mp4v` → `avc1` → `H264`. Nếu đổi độ phân giải giữa lúc ghi, frame được
resize cho khớp file; file rỗng bị xoá.

## Xử lý lỗi & ổn định

- **Camera lỗi/chưa cắm:** task capture không chết, retry `esp_camera_init()`
  mỗi 5 s; mạng và control vẫn chạy, `cam=0`, PC hiển thị cảnh báo.
- **Không có frame > 4 s** (DMA/JPEG treo): task capture tự `esp_camera_deinit()`
  + init lại camera. Đổi `framesize` cũng deinit + init lại (không gọi
  `set_framesize()` giữa lúc DMA đang chạy để tránh NO-SOI/mất đồng bộ PLL).
- **Thiếu PSRAM / init buffer lớn thất bại:** tự lùi về buffer mặc định XGA.
- **Watchdog mềm:** nếu 60 s không có heartbeat (stream/control/capture) và đã
  qua 30 s boot grace → `esp_restart()`. Mất client quá 5 phút sau khi từng kết
  nối → restart một lần để client nối lại.
- **Kênh video đứt:** đóng socket, `camera_set_stream_active(false)` (về 1 fps),
  discovery lại và kết nối lại; kênh control đóng theo phiên video và tự mở
  lại sau tối đa 10 s.
- **Mất WiFi:** event handler tự `esp_wifi_connect()`; supervisor chỉ gọi lại
  nếu >15 s không có sự kiện WiFi nào. Không reboot liên tục khi SSID/router
  chưa có.
- **Cổng 1557/1558/5559/5006 bị chương trình khác chiếm:** client báo lỗi và
  thử mở lại mỗi 5 s (trong lúc đó ESP32 không tìm thấy PC và retry discovery).
- **TCP video:** `TCP_NODELAY`, `SO_KEEPALIVE`, `SO_SNDTIMEO = 10 s`; buffer
  TCP lwIP tăng trong `sdkconfig.esp32s3cam`. `send()` lỗi thì đóng kết nối để
  client nối lại thay vì gửi lại nửa frame làm hỏng JPEG.

## Cấu trúc mã nguồn chính

- `src/main.c`: khởi tạo NVS, WiFi, task mạng và task camera.
- `src/esp_network.c`: WiFi STA, UDP discovery/announce, TCP video + control,
  lệnh `CFG/PING/STAT/RESTART`, hàng đợi gửi frame 2 slot.
- `src/esp_video_capture.c`: cấu hình mặc định HD, sanitize, áp dụng lên OV2640
  (XCLK 8 MHz + 2x nội bộ, COM2/COM8, DSP sharpness 0x92/0x93, crop RAW), task
  capture và thống kê.
- `include/esp_video_capture.h`: `cam_config_t`, `cam_stats_t`, API hàng đợi.
- `record_new.py`: client PC, bảng điều khiển Tkinter, preset lọc ảnh, ghi MP4.
- `record_settings.json`: thông số lưu gần nhất (khớp mặc định firmware/UI).
