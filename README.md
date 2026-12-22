# Esp32_camera_server (ESP32-S3-CAM + OV2640)

**ESP32-S3-CAM** (cảm biến **OV2640**) làm **server camera**, PC chạy Python
(`record_new.py`) làm **client + bảng điều khiển** để xem stream và chỉnh thông
số camera theo thời gian thực. Firmware chỉ hỗ trợ OV2640; các driver cảm biến
khác đã bị tắt trong `sdkconfig.esp32s3cam` cho nhẹ và ổn định hơn.

## Kiến trúc & cổng

| Kênh | Chiều | Cổng | Nội dung |
|------|-------|------|----------|
| UDP announce | ESP32 → broadcast | 5006 | `ESP32 <ip> 1557` mỗi 5 s (PC quét để biết IP) |
| UDP discovery | ESP32 ↔ PC | 5559 | ESP32 broadcast `DISCOVER_SERVER`; PC trả `KEY-IP <ip>` (và broadcast `KEY-IP` + **unicast tới IP ESP32 đã biết** mỗi ~2 s). ESP32 dùng **IP nguồn** của gói |
| TCP video | PC → ESP32 auth, sau đó ESP32 → PC | 1557 (PC listen) | PC gửi `pass187631\n`; ESP32 trả `AUTH_OK\n` rồi stream `[uint32 len][uint32 seq][JPEG]` — `len = 4 + JPEG`, `seq` tăng dần (bỏ 0) để PC phát hiện frame trùng/cũ; PC vẫn nhận được định dạng cũ `[len][JPEG]` (nhận diện bằng SOI JPEG ở byte đầu payload) |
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
phân`, key phải biết; với các trường thông thường giá trị phải nằm trong miền
cho phép, nếu **bất kỳ** key/value sai thì cả dòng bị từ chối (`ERR invalid`),
không áp dụng nửa vời. Riêng 4 trường crop (`crop_left/right/top/bottom`) nhận
mọi số nguyên rồi **kẹp** (clamp) thay vì từ chối cả lệnh — ví dụ
`crop_right=2000`/`crop_top=2000` trên 1280x720 được kẹp về 1600/1200 ở bước
parse, rồi `cam_config_sanitize()` kẹp tiếp về đúng `width-1`/`height-1`
(1279/719), log cảnh báo `CFG ... clamped to ...` và `STAT` báo giá trị cuối.
Sau đó `cam_config_sanitize()` kẹp lại toàn bộ tham số lần cuối trước khi ghi
thanh ghi.

### Thứ tự khởi động (`src/main.c`)

1. `nvs_flash_init()`.
2. `wifi_init_sta()`: chờ có IP hợp lệ; bật TX power tối đa 20 dBm (ép lại mỗi
   10 s), băng thông 20 MHz (`HT20`), tắt WiFi power-save.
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
| Brightness / Contrast / Saturation | **0 / 0 / 0** (trung tính theo app note §11) | -2 .. 2 |
| Sharpness / AE level | **0 / 1** (sharp 0 = DSP 0x02; AE +1 sáng tự nhiên, ít cháy highlight hơn +2) | -2 .. 2 |
| AWB | **1 = simple AWB** (trung tính, tự nhiên; `0` advanced bị ám tím/hồng nặng trên module này) | 0 / 1 |
| Denoise | **0** | 0 .. 8 (OV2640 driver bỏ qua) |
| Gain ceiling | **2** (~8x, tránh nhiễu màu khi gain quá cao) | 0 .. 6 |
| JPEG quality | **10** (số nhỏ = chi tiết hơn/file lớn hơn; HD q10 ~85–100 KB, q8 ~108–120 KB nét hơn nhưng nhiều hạt, q12 ~77–85 KB mềm hơn) | 0 .. 63 |
| Resolution (`framesize`) | **13 = 1280x720 HD** | 0 .. 13 (`FRAMESIZE_HD`) |
| FPS | **20** (nhịp capture; FPS gửi thực do link quyết định) | 1 .. 30 (PC UI 1 .. 30) |
| Auto exposure / auto gain | **1 / 1** | 0 / 1 |
| AEC/AGC enable | `aec=1`, `agc=1` | 0 / 1 |
| `aec2` (chế độ AEC DSP thay thế) | **0** | 0 / 1 (checkbox trên UI Sensor) |
| `clkdiv` / `night` (timing OV2640) | **0 / 1** (night=1 bật auto frame rate + extra lines `0x2D/0x2E`: AEC kéo dài phơi sáng thay vì đẩy gain → giảm hạt/nhiễu và giảm kích thước JPEG) | 0 .. 7 / 0 .. 3 (slider trên UI Sensor) |
| `banding` (banding filter 50/60 Hz) | **0** | 0 / 1 (checkbox trên UI Sensor) |
| `xclk_mhz` / `clk2x` (xung cảm biến) | **8 / 1** (8×2 = 16 MHz — ưu tiên chất lượng ảnh) | 8..20 / 0..1 (xung ≤ 24 MHz) |
| `pclk_div` (R_DVP_SP 0xD3) | **0 = boost (4)** | 0..63 (1..63 ghi thẳng) |
| Manual exposure / gain | 400 / 0 | 0 .. 1200 / 0 .. 30 |
| BPC / WPC / LENC / RAW gamma | **1 / 1 / 1 / 1** | 0 / 1 |
| Mirror / V-flip / WB / Effect | 0 / 0 / 0 (Auto) / 0 (None) | WB 0..4, Effect 0..6 |
| Banding filter | **0 = tắt** (xem lý do ở mục cảm biến) | 0 / 1 |
| Crop Left / Right / Bottom / Top | **0 / width-1 / 180 / 420** (dải giữa; HD 1280x720: 0 / 1279 / 180 / 420 = 1280x240; XGA 1024x768: 0 / 1023 / 180 / 420; VGA 640x480: 0 / 639 / 180 / 420) | kẹp theo resolution |

**Crop áp trên cảm biến OV2640 (ESP32)** theo tọa độ tuyệt đối (`Left < Right`,
`Bottom < Top`, `Bottom/Top` tính từ đáy ảnh RAW, trước khi xoay hiển thị; mặc
định mới là dải giữa `Bottom 180, Top 420`, ví dụ 1024x768: `Left 0, Right 1023,
Bottom 180, Top 420`). Resolution thấp không chứa được `Top=420` (`h <= 420`,
tức 480x320 trở xuống) tự fallback full khung `0/w-1/0/h-1`. Giá trị vượt max
được kẹp về `width-1`/`height-1`; nhập `Left >= Right` tự sửa `Left = Right - 1`
(nếu `Right = 0` thì đặt `Right = 1` để giữ `Left < Right`), nhập
`Right <= Left` tự sửa `Right = Left + 1`; tương tự `Bottom/Top`. Trong
firmware, cả 4 = 0 (client cũ) được coi là full khung. Firmware tính cửa sổ RAW
`HSIZE/VSIZE/XOFFL/YOFFL/VHYX/TEST` và kích thước JPEG output
`ZMOW/ZMOH/ZMHH` trên DSP OV2640 (đơn vị thanh ghi 4 px, cửa sổ luôn >= output
vì DSP không upscale). Ảnh JPEG OV2640 xuất theo block **16x8 px**, nên output
width được làm tròn xuống bội 16 và height bội 8; kích thước dưới **96x96**
không cho frame ổn định nên được nâng tối thiểu 96x96, căn giữa vùng crop yêu
cầu. Firmware stream đúng vùng crop với kích thước nhỏ hơn (`STAT res=` và
kích thước JPEG khớp nhau) — frame nhỏ hơn nên ít byte hơn và FPS gửi tăng
(đo thực tế link tốt: HD full ~5–6 fps / ~52–73 KB mỗi frame; crop 640x360
~9–10 fps / ~16–19 KB; crop 400x296 ~9–11 fps / ~7–9 KB; 96x96 ~10 fps /
~1–3 KB; số liệu dao động theo link 2.4 GHz). Trên PC,
`prepare_display_frame()` **không cắt lại** frame đã crop ở firmware: chỉ xoay
theo `view_rotate` (mặc định 0° — ảnh đang nằm ngang, thẳng đứng sẵn; chọn
90/180/270° nếu module gắn xoay), rồi **tự phóng to/thu nhỏ đồng đều
(contain)** frame cho vừa chiều rộng **hoặc** chiều cao của khung landscape cố
định (`1280x720`), giữ đúng tỉ lệ, căn giữa, phần dư để đen. Nhờ vậy ảnh luôn
hiển thị trong khung landscape và crop nhỏ được auto-enlarge không méo.

### Bộ lọc ảnh phía PC (chỉ hiển thị, không gửi xuống ESP32)

`record_new.py` mặc định dùng preset **`hd`** cho `CameraLink` + Tkinter
preview (không ảnh hưởng file MP4 đang ghi). **Toàn bộ tham số cảm biến trên UI
Sensor được gửi xuống ESP32** (kể cả `aec2`, `clkdiv`, `night`, `banding`, crop)
và được firmware đọc lại trong `STAT`; phần PC (filter/rotation/crop hiển thị)
chỉ chạy trên frame nhận từ ESP32 và **không bao giờ** nằm trong lệnh `CFG`:

| Preset `hd` | Giá trị |
|---|---|
| PC Brightness / Contrast / Gamma | **8 / 100 % / 90 %** (sáng rõ hơn, không cháy highlight) |
| PC Denoise (bilateral) / Clarity | 15 / 25 % |
| PC Sharpen | 80 % |
| Local contrast boost (CLAHE) | Tắt (có thể bật tay khi cần) |

Preset `hd` làm nét rõ hơn trên frame HD nhưng vẫn giữ soft-threshold + limit
chống halo nên không tạo quầng hay khuếch đại hạt quá mức; thứ tự pipeline: cắt viền mép (nếu có) → **một lần**
chuyển BGR→YCrCb cho toàn bộ denoise + chỉnh sáng/nét (thay vì YCrCb rồi LAB
như trước, tiết kiệm ~2 lần convert/frame) → bilateral denoise trên Y +
Gaussian chroma (sigma Y `6 + 0.45·denoise`, sigma chroma `0.9 + denoise/35`;
d=3 khi denoise ≤ 35, d=5 khi > 35) → **temporal IIR khử nhiễu theo thời gian**
(chỉ khi hiển thị trực tiếp, có motion mask chống bóng/ghost; không áp dụng khi
ghi MP4) → brightness/contrast bằng **LUT xoay quanh xám 128**
(`alpha·(x-128)+128+bright`, không kéo lệch sắc độ) → gamma + clarity + sharpen
trên **kênh Y** (không lệch màu, không cần chuyển LAB); CLAHE chỉ chạy khi
checkbox được bật. Cả **sharpen** và **clarity** đều dùng `_unsharp_gray` có
**soft-threshold** + **limit chống halo**:
- Sharpen: ngưỡng `2 + denoise/50`, limit clip phần detail bổ sung
  ±`16 + 24·pct/100`, hệ số `pct/100 * 1.25`; `pc_sharpen > 100` tự chuyển
  **2-pass** (bán kính 0.9, ngưỡng +0.8, amount chia 1.6) để tăng chi tiết mịn
  mà không phóng đại hạt;
- Clarity (bán kính 3.0): ngưỡng `2 + denoise/50`, limit ±`12 + 12·pct/100`,
  hệ số `pct/100 * 1.2` — trước đây clarity không có ngưỡng/limit nên khuếch
  đại cả nhiễu nhỏ và tạo quầng; nay chỉ tăng tương phản cục bộ thật.
- **Ưu tiên chi tiết vùng giữa:** kết quả clarity + sharpen được trộn với ảnh
  nền (sau sáng/tương phản/gamma/CLAHE) bằng mask elip mượt
  `_center_detail_masks` (`cv2.blendLinear`, ~0.6 ms/frame 720p): bán kính đầy
  đủ 0.40, giảm dần tới 1.10 → giữa ảnh 100%, mép/góc còn 35%. Chủ thể giữa
  khung được tăng nét đầy đủ; rìa ống kính 160° (vốn mờ/méo) chỉ tăng nhẹ nên
  không khuếch đại nhiễu/quầng.
- Temporal IIR: trọng số Y `0.32 + 0.0035·denoise` (tối đa 0.65), chroma
  `0.40 + 0.0038·denoise` (tối đa 0.78); vùng có chênh lệch Y sau blur > ngưỡng
  `12 + 0.08·denoise` (dilate 1 px) được lấy nguyên từ frame hiện tại để không
  bị bóng khi có vật chuyển động. State tự xoá khi mất kết nối hoặc đổi kích
  thước frame.
Tính bằng LUT 256 mục + phép toán uint8 SIMD + blendLinear của OpenCV (~30
ms/frame 1280×400, ~50 ms/frame 1280×720 ở preset `hd`). Đo A/B có kiểm soát
trên cùng frame HD (`night=1`, gain 1, 1280×400, raw Laplacian var 32.2,
residual 1.26, chroma noise 0.83): trước khi thêm mask ưu tiên giữa, `hd` cũ
(denoise 10, clarity 20, sharpen 55) nét ×2.23 / nhiễu ×1.41 (71.9 / 1.78);
`hd` mới (denoise 15, clarity 25, sharpen 80) nét ×2.91 / nhiễu ×1.60
(93.8 / 2.01, chroma 0.52 — giảm so với raw), tức nét hơn +30 % mà nhiễu chỉ
+13 %. Với mask ưu tiên giữa: toàn ảnh Laplacian 60.6 (×1.88), residual 1.59
(×1.26), chroma 0.51; riêng **vùng giữa** 20.0 → 41.8 (×2.09), còn góc ảnh
Laplacian 3.9 → 1.7 và residual 0.52 → 0.31 (rìa sạch hơn, không bị gắt).
Mặc định sáng mới **brightness 8 + gamma 90 %** (LUT trên kênh Y, không lệch
màu): mean 54.8 → 71.5 (+30 %), p99 151 → 167, pixel cháy sáng (≥250) chỉ
0.02 %, độ nét/nhiễu gần như không đổi (Laplacian 60.9, residual 1.60, chroma
0.50) — ảnh sáng rõ hơn mà không kéo quầng hay bệt highlight.
Bật temporal IIR lúc hiển thị: chênh lệch frame–frame 1.81 → 1.21 và residual
cuối 1.51 / Laplacian 57.9. `clarity` (20/30/45) nét ×2.13 / nhiễu ×1.29;
`sharpen` mới (denoise 20, clarity 25, sharpen 100) nét ×3.26 / nhiễu ×1.65;
`low-light` và `denoise` giảm nhiễu (~×0.63–0.66) và giữ độ nét ~×0.88–0.94.
CLAHE tắt trong mọi preset vì clipLimit 2.5 một mình kéo
PSNR xuống ~18 dB (nhiễu ô vuông thành đốm hạt khắp tường/trần, ảnh gắt).
Ngoài preset còn `none`, `low-light` (tùy chọn cho cảnh rất tối, nâng sáng
mạnh hơn) và chế độ `custom` khi kéo tay. Trên PC
`prepare_display_frame()` ~15 ms/frame.
File `record_settings.json` có `version`; khi nâng lên **12**, file v1..v8
(XGA/240x240/400x296, q6/q8/q26, ae_level 2, AWB advanced, sharpness mapping cũ,
banding bật, CLAHE mạnh, crop kiểu cũ...) được bỏ qua một lần; file v9 được giữ
nguyên crop/xoay/preset người dùng và chỉ tự nâng `night` từ 0 lên 1; file v10
được giữ nguyên crop/xoay/ánh sáng/tương phản/gamma/clahe và mọi thiết lập cảm
biến, chỉ nâng thông số làm nét PC cũ (preset `hd`/`sharpen` cũ hoặc `custom`
trùng đúng bộ số cũ: `10/20/55` → `15/25/80`, `20/25/70` → `20/25/100`).
**v11 → v12** đặt mặc định mới: crop đang full khung cũ (hoặc toàn 0), hoặc
dải trung gian `320/480` chưa phát hành, đổi sang dải giữa
**Bottom=180/Top=420** theo resolution hiện tại; preset `hd` và `custom` kiểu
hd cũ (`denoise/clarity/sharpen` = `15/25/80`, brightness `0`/`-1`, gamma
`100`) nâng lên **brightness 8, gamma 90 %**; giữ nguyên crop tùy chỉnh, xoay,
cảm biến và các thông số PC khác.

## Cảm biến, XCLK và các ghi đè OV2640

- **XCLK chạy liên tục** qua LEDC do driver `esp_camera_init()` dựng (theo cấu
  hình `xclk_mhz`, mặc định 8 MHz → ×2 = 16 MHz); firmware **không gate XCLK theo từng
  frame** nữa. Gate XCLK từng frame làm AEC/AGC không hội tụ được (ảnh tối) và
  giới hạn capture còn ~1–4 fps.
- **OV2640 nội bộ 2x:** ngay sau init và sau mỗi lần `set_framesize()`,
  `ov2640_apply_xclk_2x()` bật/xoá bit7 của `CLKRC (0x0111)` theo `clk2x`, nên
  cảm biến **8 MHz × 2 = 16 MHz** (mặc định — ưu tiên chất lượng ảnh; đổi xung
  phải re-init camera vì LEDC nằm trong `esp_camera_init`). **Đo live: FPS tỉ lệ
  thuận xung cảm biến, nhưng chất lượng đổi khi cảnh tối:**
  - **16 MHz** (mặc định): `exp` chạm trần 1247, **gain 4–5**, ảnh sạch — HD
    q10 ~10–11 fps;
  - **24 MHz**: ~15 fps HD, NHƯNG mỗi dòng phơi sáng ngắn hơn → AEC phải tăng
    **gain 13–18 → nhiễu hạt/grain** khi cảnh tối. Nếu dùng 24 MHz trong cảnh
    tối, bật **`night=1`** (extra exposure lines) để gain trở lại 5 (ảnh sạch,
    FPS ~10.3). Cảnh đủ sáng (exp không chạm trần) thì 24 MHz chỉ có lợi về FPS.
  - **20 MHz** (10×2): trung gian ~12 fps, gain ~8.
  Trần phần cứng OV2640: mode UXGA (HD 1280×720) ~15 fps @ 24 MHz; mode
  SVGA/VGA/CIF đạt **30 fps** (SVGA crop 640×360 đo được 31 fps) — đổi
  Resolution xuống ≤ 800×600 + FPS 30 thay vì tăng XCLK nếu muốn nhanh mà vẫn
  giữ gain thấp. `R_DVP_SP (0xD3)` mặc định driver = 12 (UXGA) / 8 (SVGA);
  firmware ghi đè `pclk_div` (boost=4) sau `set_window()`.
- **`night` mặc định = 1 (chỉ có tác dụng khi `aec=1`):** night dùng auto
  frame rate + extra lines (`0x2D/0x2E`) do AEC tự điều chỉnh nên khi thiếu
  sáng AEC kéo dài phơi sáng thay vì đẩy gain. Đo live (HD crop 1280×400, 16 MHz,
  q10, `ae_level=1`, `gainceiling=2`, `banding=0`):
  - `night=0`: gain 49, JPEG ~49 KB, `send=250ms`, `noise_resid_std=2.27`,
    `chroma_noise=1.76`, ảnh nhiễu hạt rõ;
  - `night=1`: gain 4–9, JPEG ~31 KB, `send=0–10ms`, `noise_resid_std=1.44`,
    `chroma_noise=0.90`, `Capture 5.8–7.4 frame/s`, ảnh sạch hơn rõ rệt;
  - `night=2/3`: chất lượng gần như tương đương (noise ~1.38–1.42) nhưng FPS
    công bố thấp hơn (5.0–5.8), nên mặc định dùng `night=1`.
  Khi `aec=0` (manual), firmware ép `night=0` (`COM1` dummy frame=0,
  `REG0F=0`, `EXL=0`) để `aec_value` đúng là số dòng phơi sáng; trước đây
  `EXL` cũ (1248) từ lúc auto còn sót lại, cộng với `aec_value=791` thành 2039
  dòng + dummy frame làm FPS kẹt ~3.3 bất kể crop. Live sau khi sửa: XGA crop
  1024×400, manual 791/gain 2, `night=1` → `EXL=0`, `Capture 10.0 frame/s`
  (thay vì 3.3). `xclk_mhz=10/12` (20/24 MHz) trên link yếu làm `send` tăng
  ~1.1–1.2 s và FPS giảm mạnh; giữ 8 MHz ×2 = 16 MHz cho ảnh sạch/ổn định.
- **COM2 (`0x0109`)**: xoá bit[1:0] → DVP output drive 1x (giảm nhiễu).
- **COM8 (`0x0113`)**: xoá bit5 → **tắt banding filter** (`banding=0` mặc định).
  Đo thực tế trên board này: bật banding giới hạn phơi sáng `exp` ~832 và đẩy
  gain lên ~18..26, sinh nhiễu chấm xanh ở vùng tối; tắt banding cho
  `exp` ~1125..1247, gain thấp hơn (0..8) và ảnh sạch, tự nhiên hơn. Các dòng
  night mode (`0x2D/0x2E`/`EXL`) cũng được xoá rõ khi tắt night mode để tránh
  sót `EXL` làm cháy sáng.
- **SDE (brightness/contrast/saturation/effect)** ghi một khối duy nhất qua
  thanh ghi gián tiếp `0x00` (bitmask `0x04`/`0x02`/`0x18`/`0x40`, app note
  §11) thay vì gọi lẻ từng trường; mặc định `0/0/0/0` trung tính.
- **OV2640 không có thanh ghi trần phơi sáng theo FPS/`0x3A02/0x3A03`**;
  `STAT` luôn báo `maxexp=0`. `exp` đọc từ `REG45/AEC/REG04` (0..1200),
  `gain` đọc từ thanh ghi GAIN thô (`0x00..0xFF`, 255 = tối đa).
- **AWB / AE:** `awb=1` bật simple gray-world AWB (`DSP 0xC7` bit4=1), cho màu
  trung tính/tự nhiên; `awb=0` (advanced) đo thực tế bị ám tím/hồng nặng. Mặc
  định `wb_mode=0` (auto) + `awb=1`. `ae_level=1` (AE target +1) sáng tự nhiên
  và ít cháy highlight hơn `ae_level=2` (làm cháy đèn trần); `ae_level=0` tối
  hơn rõ rệt. `gainceiling=2` (~8x) tránh nhiễu màu khi phòng tối.
- **Sharpness / denoise:** `set_sharpness()`/`set_denoise()` của driver OV2640
  trả `-1` (không hỗ trợ). Firmware tự ghi bộ làm nét DSP qua 2 thanh ghi
  factory-reserved `0x0092`/`0x0093` (không có trong datasheet Table 12):
  slider `-2..+2` ánh xạ `{0x00, 0x01, 0x02, 0x04, 0x10}`, mặc định `0` →
  `0x02`; luôn xoá bit5 (manual), **không bao giờ** bật bit5 auto vì auto bị
  kẹt mềm và mức nét sau đó không phục hồi được (phải reset). Đo thực tế:
  `0x00..0x04` sạch/gần tương đương, `0x08` mờ rõ, `0x10` rất mạnh có quầng
  trắng, `0x1F` mờ + nhiễu; `+2` chỉ dùng khi chấp nhận halo. A/B có kiểm soát
  (cùng cảnh, đã hội tụ AEC, 1280×400): `+1` (`0x04`) không nét hơn `0` (`0x02`)
  mà gradient còn giảm nhẹ (13.78 → 13.45), residual 1.26 → 1.22; `+2` (`0x10`)
  tăng Laplacian nhưng residual 1.26 → 2.57 (quầng rõ). Vì vậy mặc định giữ
  sensor sharpness `0` và làm nét ở PC. Đọc lại SCCB
  `0x92/0x93` luôn trả `0x03/0x05` nên không dùng để kiểm chứng. Denoise cảm
  biến vẫn không tác dụng — PC bilateral đảm nhiệm. Các tham số ISP còn lại
  (SDE/WB/BPC/WPC/LENC/RAW gamma) vẫn có tác dụng.

## Hiệu năng thực tế & giới hạn đường truyền

- **Pacing gửi frame (cố định trong firmware):** `send_frame_paced()` chia mỗi
  frame thành khối **8192 B** và nghỉ **500 µs** giữa các khối
  (`VIDEO_TX_CHUNK_BYTES`/`VIDEO_TX_PAUSE_US` trong `src/esp_network.c`). Đẩy cả
  frame một lúc vào hàng đợi WiFi 2.4 GHz yếu dễ dồn burst → mất gói/retransmit/
  stall TCP; chunk nhỏ giữ đường truyền ổn định hơn. Trên link yếu (q10 ~91 KB),
  A/B đo được: gửi cả frame 2.54/2.82 fps; chunk 4096/500 µs 3.26/2.49 fps;
  chunk 4096/200 µs 1.65/2.12 fps; **8192/500 µs 3.73/3.28 fps** — nên
  `8192/500` được chọn làm mặc định. Khi link tốt hơn, cùng cơ chế này đạt
  ~8–10 fps ở HD q10.
- **Buffer TCP:** `CONFIG_LWIP_TCP_SND_BUF_DEFAULT=115000` (WND 131072, MSS
  1440) trong `sdkconfig.esp32s3cam`; ESP32 lwIP **không hỗ trợ đặt
  `SO_SNDBUF` runtime** nên phải chỉnh lúc biên dịch. Công suất phát được ép
  lại 20 dBm mỗi 10 s (và `WIFI_PS_NONE`) để tránh driver tự hạ công suất.
- **Thông lượng thực tế phụ thuộc mạnh vào link 2.4 GHz:** các lần đo gần đây
  (RSSI -63..-68 dBm, ping 26–395 ms, kênh 11 đông) chỉ đạt ~100–400 KB/s;
  cùng firmware HD q10 frame ~64–103 KB (tùy cảnh) nhận được ~1.4–3.7 fps,
  `send` 400–1500 ms. Ở thời điểm link tốt hơn trước đó đạt ~900 KB/s và
  ~8–10 fps. **Đo lại với link tốt (rssi -30):** HD 1280×720 q10 @ 16 MHz
  **~10–11 fps** (gain 4–5, ảnh sạch — mặc định); @ 24 MHz **~15 fps** nhưng
  gain 13–18 (grain khi tối) hoặc ~10.3 fps + gain 5 nếu bật `night=1`;
  SVGA 800×600 **25.7 fps**, SVGA crop 640×360 **31 fps**, VGA **31 fps**.
  Link vẫn có thể làm giảm FPS khi sóng yếu; FPS gửi thực tế thay đổi theo
  nhiễu sóng/AP.
- **Chất lượng JPEG:** mặc định **q10** (~85–100 KB/frame HD) cho chi tiết tốt;
  q8 (~108–120 KB) nét hơn nhưng nhiễu hạt rõ hơn; q12 (~77–85 KB) và q14
  (~68–76 KB) mềm hơn. Các mức này đã quét thực tế trên cùng cảnh; q10 là cân
  bằng giữa chi tiết và kích thước frame.
- **Ảnh HD 1280x720 + banding tắt + sharpness/SDE trung tính + AWB simple +
  AE +1 + night=1:** stream ổn định toàn khung 1280x720, `exp` ~1125–1247
  (night=1 có thể kéo dài thêm bằng extra lines), `gain` thấp (0–16 tùy ánh
  sáng), `bad=0`, không có NO-SOI/NO-EOI. So với cấu hình cũ bật banding filter
  (gain ~18–26, nhiễu chấm xanh, frame phình ~100–180 KB dễ stall) hoặc
  XGA/q13/gain ceiling 3 (chỉ ~0.7 fps, ảnh tối), cấu hình hiện tại cho ảnh tự
  nhiên, sạch và giữ chi tiết tốt hơn trong phòng tối.
- **Không còn adaptive FPS cap:** đã bỏ hoàn toàn cơ chế hạ trần FPS khi link
  chậm. Hàng đợi **2 slot PSRAM zero-copy** luôn gửi frame mới nhất; nếu link
  chậm thì slot `READY` cũ bị thay thế / frame mới bị bỏ (đếm vào `drop`), DMA
  và cảm biến vẫn chạy đều.
- Đổi crop giữa lúc stream: firmware áp cửa sổ DSP/output mới (`set_window`),
  xả frame `READY` cũ, bỏ 2 frame warm-up rồi áp lại toàn bộ thiết lập chất
  lượng (XCLK 2x, JPEG quality, SDE, sharpness, AWB, timing...). Frame nhỏ hơn
  nên giảm byte truyền và **chỉ tăng FPS khi nút cổ chai là truyền JPEG/Wi-Fi**;
  crop chỉ đổi cửa sổ DSP/output, **không đổi mode/timing đọc cảm biến**. Trên
  XGA/HD (mode UXGA, XCLK 16 MHz) trần đọc ~8–10 fps bất kể crop — đo live
  1024×400 q10 JPEG chỉ ~13 KB nên mạng không phải nút cổ chai; muốn >10 fps
  phải chọn resolution ≤ SVGA (mode SVGA ~25–31 fps) hoặc tăng `xclk_mhz`
  (24 MHz ~15 fps, nhiều grain khi tối). PC cũng lọc trên canvas cố định theo
  resolution nên crop không giảm CPU filter phía PC. PC chỉ xoay +
  contain-scale frame nhận được. Nếu cần đổi resolution thì vẫn re-init camera
  như cũ.
- Nếu cần FPS cao hơn: tăng `quality` (số lớn hơn = file nhỏ hơn, ví dụ q12/q14),
  hoặc hạ độ phân giải, hoặc đặt board gần router / anten ngoài. Preset PC `hd`
  (denoise 15, clarity 25, sharpen 80 + temporal IIR khi hiển thị) tăng nét rõ
  trên kênh Y với soft-threshold/limit chống halo và **dồn chi tiết vào vùng
  giữa** (giữa 100%, mép ~35%), không kéo sáng/CLAHE gây quầng; muốn sáng hơn
  nữa có thể dùng preset `low-light` hoặc chiếu thêm đèn.

## Đọc `STAT`

Ví dụ:
`STAT fps=8.7 frames=3410 bad=0 len=93283 exp=1247 maxexp=0 gain=15 ae=197 send=820ms fs=13 q=10 gc=2 res=1280x240 cam=1 rssi=-66 txp=80 heap=6909676 min=6771928 iheap=188739 psram=6752684 stream=1 crop=0,1279,420,180 aec=1 agc=1 bpc=1 wpc=1 lenc=1 raw_gma=1 awb=1 sh=2 hm=0 vf=0 pclk=4 xclk=8 clk2x=1`

| Trường | Ý nghĩa |
|---|---|
| `fps` | Số frame capture **được đưa vào slot** trong cửa sổ 10 s gần nhất (nhân 10), **không phải** FPS gửi qua mạng. Khi link stall làm đầy cả 2 slot, frame bị bỏ nên giá trị này giảm; FPS nhận thực tế ≈ `1000 / send_ms` (và đo ở client). |
| `frames` / `bad` | Tổng frame capture từ lúc boot / số frame bị bỏ vì thiếu SOI (`0xFFD8`) |
| `len` | Kích thước JPEG frame gần nhất (byte) |
| `exp` / `maxexp` | Exposure hiện tại / trần exposure (OV2640 luôn `0`) |
| `gain` | Gain thô (`255` = max) |
| `ae` | Byte `COM8` thô: `197` (`0xC5`) = auto AEC+AGC, `196` (`0xC4`) = manual AEC, `192` (`0xC0`) = manual cả hai — khớp `aec`/`agc` sau khi PC gửi `aec`/`agc` |
| `send` | Thời gian `send_frame_paced()` của frame gần nhất (ms, gồm chunk 8 KB + nghỉ 500 µs) |
| `fs` / `q` / `gc` | framesize / quality / gain ceiling đang cấu hình |
| `res` | Kích thước khung stream thực tế đang áp dụng (bằng resolution khi full; bằng output JPEG đã lượng tử hoá bội 16x8, tối thiểu 96x96 khi crop trên cảm biến) |
| `cam` | 1 = camera đã init, 0 = lỗi/chưa cắm (đang retry mỗi 5 s) |
| `rssi` / `txp` | RSSI WiFi (dBm) / công suất phát (0.25 dBm; `80` = 20 dBm) |
| `heap` / `min` / `iheap` / `psram` | RAM nội trống hiện tại / thấp nhất / RAM nội trống (byte) / PSRAM trống |
| `stream` | 1 = đang có client, 0 = chế độ chờ 1 fps |
| `crop` | `left,right,top,bottom` đã sanitize (tọa độ RAW; firmware đặt cửa sổ crop + output JPEG trên DSP OV2640, PC chỉ xoay + auto-enlarge) |
| `aec` / `agc` / `bpc` / `wpc` / `lenc` / `raw_gma` / `awb` / `hm` / `vf` | Bit read-back thực từ cảm biến/COM (`1`=bật, `0`=tắt): AEC/AGC enable (`COM8`), BPC/WPC (`COM4`), lens correction/raw gamma/DSP CTRL bits, AWB enable (`COM22`), mirror/flip (`REG04`); dùng để kiểm chứng `CFG` PC gửi xuống |
| `sh` | Mức DSP sharpness **đã ghi** (`0x00/0x01/0x02/0x04/0x10` = `0/1/2/4/16` ứng với slider -2/-1/0/+1/+2). DSP `0x93` trên module này luôn đọc lại `0x05` nên không thể xác nhận read-back; `sh` là giá trị firmware đã áp dụng, không phải giá trị đọc ngược |
| `pclk` / `xclk` / `clk2x` | PCLK divider code (mặc định `4` = 0xD3), XCLK MHz từ cấu hình, OV2640 nội bộ 2x (`CLKRC` bit7) đã bật (`1`) hay chưa |

## Chạy / nạp firmware

```bash
# Nạp firmware (platformio, board esp32-s3-devkitc-1, flash 16MB, OPI PSRAM)
pio run -e esp32s3cam -t upload

# Chạy client trên PC (cùng mạng 2.4 GHz với ESP32)
python record_new.py
```

Cửa sổ Tkinter chứa toàn bộ điều khiển. **Show video** mở cửa sổ OpenCV; `q`
trong cửa sổ video hoặc đóng bảng điều khiển để thoát. Khung hiển thị luôn là
landscape cố định theo resolution (vd 1280x720); xoay hiển thị bằng combobox
**View rotation** (mặc định 0° — ảnh đang nằm ngang, thẳng đứng sẵn; chọn
90/180/270° nếu module gắn xoay; phần dư để đen và căn giữa). **Crop raw (px)** nhập Left/Right/Bottom/Top tuyệt đối trên ảnh RAW
(Bottom/Top tính từ đáy; mặc định dải giữa **Bottom=180, Top=420**, HD `0/1279/180/420`, XGA `0/1023/180/420`, VGA `0/639/180/420`), tự kẹp và sửa cặp sai thứ tự khi nhập; firmware crop
trên cảm biến (stream nhỏ hơn, FPS gửi tăng) và PC tự phóng to frame nhận được
giữ đúng tỉ lệ. Thay đổi slider chỉ đánh dấu nút **Send *** và lưu vào
`record_settings.json`; cấu hình được gửi khi bấm **Send** (hoặc tự đồng bộ
khi ESP32 nối lại kênh control). Nếu bỏ tick **Enable crop**, firmware nhận
full frame `Left=0, Right=w-1, Bottom=0, Top=h-1` dù các ô crop vẫn giữ giá trị
cũ trong UI/settings (tick lại rồi Send để áp dụng crop đó). Khi chuyển
AEC/AGC từ auto về manual, firmware luôn ghi lại `aec_value`/`agc_gain` (kể cả
khi giá trị không đổi) vì auto đã ghi đè thanh ghi phơi sáng/gain; `STAT`
`ae=192`, `aec=0`, `agc=0` xác nhận đã về manual. **Defaults** khôi phục cấu
hình mặc định; **Read status** gửi `STAT`; **Restart ESP32** gửi `RESTART`.
Thông số được lưu tự động vào `record_settings.json` (`ESP32CAM_SETTINGS_FILE`
để đổi đường dẫn); xoá file để về mặc định. Khi ESP32 nối lại kênh control
(`CTRL_HELLO`), UI tự đẩy lại toàn bộ 34 tham số cảm biến xuống (đồng bộ sau
reboot). Tab **Sensor** có thêm slider `clkdiv`/`night`/`pclk_div`/`xclk_mhz`
và checkbox `aec2`/`banding`/`clk2x` để mọi tham số firmware hỗ trợ đều chỉnh
được từ PC (`night` mặc định 1). **Muốn FPS cao hơn 10–11 fps mà vẫn giữ chất lượng ảnh:** chọn
Resolution ≤ SVGA (800×600 trở xuống, vd 800×600 hoặc 640×480) rồi đặt FPS
target 30 — đo live: SVGA 25.7 fps, SVGA + crop 640×360 **31 fps**, VGA 31 fps
(vẫn gain thấp). Crop trên khung HD giới hạn ~10 fps vì HD dùng mode UXGA và
xung 16 MHz; nếu chấp nhận đánh đổi grain trong cảnh tối, tăng `xclk_mhz` lên
12 (24 MHz) → ~15 fps (bật `night=1` để giảm gain).

### Ghi MP4

Nút **Record MP4** lưu stream **không qua bộ lọc PC** vào thư mục `RECORD_DIR`
(mặc định `D:\Book`, đổi bằng `ESP32CAM_RECORD_DIR`). File chia đoạn 5 phút
(`RECORD_SEGMENT_SECONDS = 300`, đặt 0 để tắt); tên
`esp32cam_YYYYmmdd_HHMMSS_mmm.mp4`, đoạn sau thêm `_p2`, `_p3`... Codec lần
lượt `mp4v` → `avc1` → `H264`. FPS ghi lấy theo FPS đo thực tế (làm tròn, kẹp
1–30) thay vì FPS target, nên stream HD ~10 fps được ghi đúng ~10 fps; chỉ
fallback về target khi chưa đo được. Nếu đổi độ phân giải/crop giữa lúc ghi,
frame được resize cho khớp file; file rỗng bị xoá. Nếu ESP32/PC mất kết nối
giữa lúc ghi: các frame trọn vẹn đã nhận vẫn được ghi nốt, file không bị hỏng
(writer được `release()` chuẩn để ghi `moov`); sau khi nối lại, frame tiếp tục
được ghi vào cùng file (cùng kích thước). Đo live khi đứt control/video/cả hai
và `RESTART` giữa lúc ghi: tự nối lại (~0.05 s / ~1.1 s / ~2.1 s; reboot
~3–5 s rồi resync toàn bộ tham số), các đoạn MP4 đọc lại bằng OpenCV đủ frame,
đúng kích thước, không có frame lỗi.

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
  lại sau tối đa 5 s. Trên PC, `_video_session` chỉ giữ **một** phiên video:
  kết nối mới đóng kết nối cũ, xoá queue frame cũ **trong cùng lock** với việc
  đổi `video_conn` (nên frame phiên cũ không thể lọt vào queue sau khi xoá),
  và mọi lần đẩy frame đều kiểm tra còn là phiên hiện tại không; phiên cũ kết
  thúc không ghi đè trạng thái/queue của phiên mới. Khi reboot rất nhanh, phiên
  mới có thể thay phiên cũ trước khi `finally` cũ kịp báo disconnect — trạng
  thái quan sát được là resync CFG + frame mới chảy lại. Kênh control PC gửi
  `PING` mỗi 5 s khi im lặng và cắt kênh nếu **không nhận** được gì trong 20 s
  (`last_ctrl_rx` chỉ cập nhật khi NHẬN, không phải khi gửi lệnh) để ESP32 mở
  lại kênh.
- **Hai thiết bị cùng mạng nhưng không thấy nhau (AP isolation):** ESP32 lưu
  **IP PC đã xác thực trong NVS** (`camnet/srv_ip`) và thử thẳng IP đó sau khi
  reboot/mất WiFi rồi mới discovery; PC gửi thêm `KEY-IP` **unicast** tới IP
  ESP32 đã biết (broadcast có thể bị router chặn). Nếu discovery/connect thất
  bại nhiều lần hoặc AP biến mất im lặng, supervisor ép `esp_wifi_disconnect()`
  + connect lại. `SERVER_IP_FALLBACK` vẫn dùng được khi cần IP tĩnh.
- **Mất WiFi:** event handler tự `esp_wifi_connect()`; supervisor kiểm tra AP
  mỗi 10 s (3 lần lỗi liên tiếp → ép nối lại), gọi lại `esp_wifi_connect()`
  nếu >15 s không có sự kiện WiFi, và disconnect+connect nếu mất >60 s. Không
  reboot liên tục khi SSID/router chưa có.
- **Không scan WiFi / không restart giữa lúc stream:** trên mạng dự phòng
  P 804, scan tìm LT29 chỉ chạy khi **không có client đang stream** (scan
  blocking làm driver chuyển kênh ~1–3 s → TCP stall, send() chậm hàng giây
  và có thể `esp_restart()` giữa lúc gửi frame làm mất dữ liệu). `esp_wifi_set_ps`
  cũng không gọi định kỳ nữa (gọi lại giữa lúc stream gây stall TX).
- **Kênh control khi link chậm:** `send_frame_paced()` gọi `ctrl_poll()` xen
  giữa các chunk 8 KB, nên `STAT`/`CFG`/`PING` vẫn được trả lời ngay cả khi
  `send()` của một frame 80–90 KB block vài giây.
- **Không mất dữ liệu gây hỏng MP4:** khung video có `seq` tăng dần (PC bỏ
  frame trùng/cũ sau reconnect), JPEG thiếu SOI/EOI bị bỏ trước khi vào queue;
  khi mất kết nối, các frame trọn vẹn còn trong queue vẫn được ghi tiếp nếu
  đang record; `_record_frame()` bỏ frame rỗng/sai kiểu, ép mảng liền mạch,
  resize khớp kích thước file khi resolution/crop đổi giữa chừng. Unit test
  và live test xác nhận file MP4 đọc lại đủ frame sau khi vừa resize vừa đứt
  mạng giữa chừng.
- **Cổng 1557/1558/5559/5006 bị chương trình khác chiếm:** client báo lỗi và
  thử mở lại mỗi 5 s (trong lúc đó ESP32 không tìm thấy PC và retry discovery).
- **TCP video:** `TCP_NODELAY`, `SO_KEEPALIVE`, `SO_SNDTIMEO = 10 s`; buffer
  TCP lwIP tăng trong `sdkconfig.esp32s3cam` (không đặt được `SO_SNDBUF` runtime
  trên lwIP ESP32). Frame gửi theo từng khối 8192 B + nghỉ 500 µs để tránh dồn
  burst làm stall link yếu. `send()` lỗi thì đóng kết nối để client nối lại
  thay vì gửi lại nửa frame làm hỏng JPEG.

## Cấu trúc mã nguồn chính

- `src/main.c`: khởi tạo NVS, WiFi, task mạng và task camera.
- `src/esp_network.c`: WiFi STA (TX 20 dBm ép lại mỗi 10 s; `WIFI_PS_NONE` chỉ
  đặt lúc connect — không gọi lại định kỳ), supervisor WiFi (kiểm tra AP, ép
  reconnect khi kẹt/mất AP), UDP discovery/announce, TCP video (pacing
  8 KB/500 µs, poll control xen giữa chunk) + control, lệnh `CFG/PING/STAT/
  RESTART`, IP PC lưu trong NVS, hàng đợi gửi frame 2 slot.
- `src/esp_video_capture.c`: cấu hình mặc định HD (q10, ae_level 1, awb 1,
  night 1, banding 0, crop giữa 0/1279/420/180, XCLK 8 MHz × 2 = 16 MHz — ưu
  tiên chất lượng ảnh), sanitize (kể cả crop tuyệt đối),
  áp dụng lên OV2640 (XCLK + 2x nội bộ, PCLK divider 0xD3, COM2/COM8 banding
  off, DSP sharpness 0x92/0x93, SDE khối, simple AWB, cửa sổ crop + kích
  thước JPEG output), task capture và thống kê.
- `include/esp_video_capture.h`: `cam_config_t` (gồm `awb`), `cam_stats_t`, API
  hàng đợi.
- `record_new.py`: client PC, bảng điều khiển Tkinter (AWB, View rotation, crop
  RAW + auto-enlarge, preset lọc ảnh `hd`), ghi MP4.
- `record_settings.json`: thông số lưu gần nhất (khớp mặc định firmware/UI,
  `version=12`; file cũ hơn được migrate khi mở).
- `tests/`: unit test hệ thống (`test_record_new_image.py` — xử lý ảnh/geometry;
  `test_record_new_system.py` — đối chiếu đủ khóa `CFG` firmware↔Python, framing
  `[len][seq][JPEG]`, thay thế phiên video, watchdog control, MP4 writer,
  bộ lọc).
