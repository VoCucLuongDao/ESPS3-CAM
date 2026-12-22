"""
ESP32-CAM client and control panel (Tkinter).

Two-channel TCP architecture:
  - Port 1557: ESP32 -> PC, binary frames [uint32 len][JPEG]
  - Port 1558: PC -> ESP32, sends "CFG key=value ..." commands and receives OK/ERR

Run:  python record.py
Exit: press 'q' in the video window or close the control panel.
"""

from functools import lru_cache
import json
import os
import re
import queue
import socket
import struct
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

import cv2
import numpy as np

# --------------------------------------------------------------------------
# Cấu hình mạng (phải khớp với include/esp_network.h)
# --------------------------------------------------------------------------
SERVER_IP = "0.0.0.0"
SERVER_PORT = 1557            # video
CONTROL_PORT = 1558           # điều khiển thông số (khớp firmware CONTROL_PORT_ACCESS)
UDP_BROADCAST_PORT = 5559     # khám phá server
AUTH_PASSWORD = "pass187631"

# Trần kích thước 1 frame hợp lệ. Firmware cấp buffer JPEG ~629 KB/frame
# (JPEG_BUF_MAX trong esp_video_capture.c) nên frame thật không vượt ngưỡng này;
# giá trị lớn hơn chỉ để chặn header hỏng/gói rác làm client cấp phát vô hạn.
MAX_FRAME_SIZE = 1024 * 1024
VIDEO_WINDOW = "ESP32-CAM Stream"

# Display-only rotation (PC side). OV2640 cannot rotate 90 deg in hardware (only
# mirror/flip), so the PC rotates the frame before showing/filtering. The
# current mount gives an upright landscape frame at 0 deg; if the module is
# mounted sideways, choose 90/180/270 deg in the UI (saved in settings).
VIEW_ROTATIONS = [("0 deg", 0), ("90 deg CW", 90), ("180 deg", 180),
                  ("270 deg CW", 270)]
DEFAULT_VIEW_ROTATE = 0

# ---- Ghi video MP4 ----
# Thư mục lưu file. Sửa trực tiếp hằng số này, hoặc đặt biến môi trường
# ESP32CAM_RECORD_DIR để ghi đè mà không cần sửa code.
RECORD_DIR = r"D:\Book"
RECORD_DIR = os.environ.get("ESP32CAM_RECORD_DIR", RECORD_DIR)
# Codec thử lần lượt (máy nào thiếu cái trước thì dùng cái sau).
RECORD_CODECS = ("mp4v", "avc1", "H264")
# Chia video thành nhiều file, mỗi file ~RECORD_SEGMENT_SECONDS giây, để lỗi/hỏng
# một file không mất toàn bộ bản ghi. Đặt 0 để tắt chia đoạn.
RECORD_SEGMENT_SECONDS = 300      # 5 phút

# Bộ lọc hiển thị (preset): mỗi preset ghi thẳng giá trị vào các thanh trượt
# PC bên dưới thay vì cộng thêm hiệu ứng, nên chọn lại nhiều lần không bị chồng
# (low-light 2 lần không sáng gấp đôi) và chọn preset xong vẫn chỉnh tay tiếp.
# Chỉ giữ các mục có ích cho chất lượng ảnh: rõ, nét, sáng, giảm nhiễu.
_PC_NEUTRAL = {
    "pc_bright": 0, "pc_contrast": 100, "pc_gamma": 100,
    "pc_clarity": 0, "pc_sharpen": 0, "pc_denoise": 0,
    "pc_clahe": 0,
}


def _preset(**overrides):
    """Preset = giá trị trung tính + các mục cần bật, nên chuyển preset luôn
    ghi đè sạch thay vì giữ lại tham số của preset trước."""
    p = dict(_PC_NEUTRAL)
    p.update(overrides)
    return p


# Edge crop (pc_crop) không thuộc preset: đó là sửa hình học ống kính.
FILTER_PRESETS = {
    "none":      _preset(),
    # Mặc định chất lượng cao cho HD (1280x720): khử nhiễu màu nhẹ + tăng nét
    # trên kênh L. Đo live A/B trên frame HD 1280x400 (night=1, gain 1, cảnh
    # nhiều chi tiết bàn phím): tăng từ (denoise 10, clarity 20, sharpen 55)
    # lên (15, 25, 80) cho Laplacian ×1.30 (71.9 -> 93.8), nhiễu residual chỉ
    # ×1.13 (1.78 -> 2.01), chroma noise giảm nhẹ (0.54 -> 0.52), FPS/CPU
    # không đổi (24.8 ms/frame 1280x400, 45.2 ms 1280x720). Denoise 15 làm sạch
    # hạt trước khi sharpen nên vẫn giữ viền nét, không tạo quầng rõ.
    # Sensor DSP sharpness vẫn để 0: đo A/B có kiểm soát cho thấy +1 (0x04)
    # không nét hơn 0 (0x02) mà còn giảm nhẹ gradient (13.78 -> 13.45) còn +2
    # (0x10) tạo quầng mạnh (residual 1.26 -> 2.57). Nét nên làm ở PC.
    # Mặc định sáng hơn: brightness +8 + gamma 90% (LUT trên kênh Y, không lệch
    # màu) — đo trên frame live 1280×400: mean 54.8 -> 71.5 (+30%), p99 151 ->
    # 167, pixel cháy sáng (>=250) chỉ 0.02% (không bệt highlight), độ nét/nhiễu
    # giữ nguyên (Laplacian 60.9, residual 1.60, chroma 0.50). Kèm mask ưu tiên
    # chi tiết giữa ảnh (giữa 100%, mép ~35%) và temporal IIR khi hiển thị.
    "hd":        _preset(pc_bright=8, pc_gamma=90, pc_denoise=15,
                         pc_clarity=25, pc_sharpen=80, pc_clahe=0),
    # Đo thực tế trên ảnh HD: CLAHE một mình kéo PSNR xuống ~18 dB (khuếch
    # đại nhiễu ô vuông/block thành đốm hạt khắp tường-trần) và làm ảnh gắt
    # hơn hẳn sharpen. Vậy các preset nét TẮT CLAHE; người dùng có thể bật
    # checkbox "Local contrast boost" thủ công nếu muốn.
    # Nét vừa phải: clarity tăng tương phản cục bộ (bán kính lớn), sharpen
    # 45% giữ chi tiết mịn; so với trước giảm sharpen 50 -> 45 để không bị
    # gắt/quầng trên nền nhiễu JPEG.
    "clarity":   _preset(pc_clarity=30, pc_sharpen=45, pc_denoise=20,
                         pc_clahe=0),
    # Nét mạnh hơn rõ rệt so với hd (clarity 25 + sharpen 100, denoise 20 để
    # làm sạch hạt trước): vẫn một pass (chỉ > 100 mới chuyển 2 pass), limit
    # halo 40 cấp xám nên viền mạnh không bị quầng trắng/đen.
    "sharpen":   _preset(pc_clarity=25, pc_sharpen=100, pc_denoise=20,
                         pc_clahe=0),
    # Tùy chọn cho cảnh rất tối (không phải mặc định): nâng sáng bằng
    # gamma/độ sáng + khử nhiễu trước khi tăng nét. Tắt CLAHE vì clipLimit 2.5
    # khuếch đại mất màu/nhiễu ô vuông thành quầng loang và hạt thô.
    "low-light": _preset(pc_bright=8, pc_gamma=88, pc_denoise=60,
                         pc_clarity=15, pc_sharpen=25, pc_clahe=0),
    "denoise":   _preset(pc_denoise=80, pc_clarity=20, pc_sharpen=30),
}
# "custom" = người dùng đang chỉnh tay, không khớp preset nào.
FILTER_MODES = list(FILTER_PRESETS) + ["custom"]
DEFAULT_FILTER_MODE = "hd"

# ---- Xử lý ảnh phía PC (chỉ ảnh hiển thị, KHÔNG gửi xuống ESP32, không ảnh
# hưởng file MP4 đang ghi) ----
# Thứ tự pipeline: crop mép ống kính -> khử nhiễu giữ cạnh -> sáng/tương phản
# -> gamma + CLAHE + clarity + sharpen (tất cả trên kênh L để không lệch màu).
# name, label, min, max, default
PC_SLIDERS = [
    ("pc_bright",   "Brightness",       -64,  64,   8),
    ("pc_contrast", "Contrast %",        50, 200, 100),
    ("pc_gamma",    "Gamma %",           40, 250,  90),
    ("pc_clarity",  "Clarity %",          0, 100,  25),
    ("pc_sharpen",  "Sharpen %",          0, 150,  80),
    ("pc_denoise",  "Denoise %",          0, 100,  15),
    ("pc_crop",     "Edge crop % (wide lens)", 0, 20, 0),
]
PC_DEFAULTS = {name: default for name, _, _, _, default in PC_SLIDERS}
PC_CLAHE_DEFAULT = 0        # CLAHE mạnh tay, dễ tạo quầng/hạt -> chỉ bật khi cần

# framesize_t của esp32-camera
FRAME_SIZES = [
    ("96x96", 0), ("160x120", 1), ("128x128", 2), ("176x144", 3),
    ("240x176", 4), ("240x240", 5), ("320x240", 6), ("320x320", 7),
    ("400x296", 8), ("480x320", 9), ("640x480 VGA", 10), ("800x600 SVGA", 11),
    ("1024x768 XGA", 12), ("1280x720 HD", 13),
]

WB_MODES = [("Auto", 0), ("Sunny", 1), ("Cloudy", 2), ("Office", 3), ("Incandescent", 4)]
EFFECTS = [("None", 0), ("Negative", 1), ("Grayscale", 2), ("Red tint", 3),
           ("Green tint", 4), ("Blue tint", 5), ("Sepia", 6)]

# Single source of truth for every parameter sent to ESP32.
# Each row: name, label, min, max, default, send_key.
CFG_PARAMS = [
    ("brightness", "Brightness", -2, 2, 0, "brightness"),
    ("contrast", "Contrast", -2, 2, 0, "contrast"),
    ("saturation", "Saturation", -2, 2, 0, "saturation"),
    ("sharpness", "Sharpness (sensor DSP)", -2, 2, 0, "sharpness"),
    ("denoise", "Denoise (0-8, OV2640 n/a)", 0, 8, 0, "denoise"),
    ("ae_level", "AE compensation", -2, 2, 1, "ae_level"),
    ("gainceiling", "Gain ceiling (0-6)", 0, 6, 2, "gainceiling"),
    ("quality", "JPEG quality (0 = best)", 0, 63, 10, "quality"),
    ("aec_value", "Manual exposure", 0, 1200, 400, "aec_value"),
    ("agc_gain", "Manual gain", 0, 30, 0, "agc_gain"),
    ("fps", "FPS target (capture pacing)", 1, 30, 20, "fps"),
    ("framesize", "Resolution", 0, 13, 13, "framesize"),
    ("wb_mode", "White balance", 0, 4, 0, "wb_mode"),
    ("awb", "AWB mode (0 advanced, 1 simple)", 0, 1, 1, "awb"),
    ("effect", "Effect", 0, 6, 0, "effect"),
    ("hmirror", "H mirror", 0, 1, 0, "hmirror"),
    ("vflip", "V flip", 0, 1, 0, "vflip"),
    ("aec", "Auto exposure", 0, 1, 1, "aec"),
    ("agc", "Auto gain", 0, 1, 1, "agc"),
    ("bpc", "BPC", 0, 1, 1, "bpc"),
    ("wpc", "WPC", 0, 1, 1, "wpc"),
    ("lenc", "LENC", 0, 1, 1, "lenc"),
    ("raw_gma", "Gamma RAW", 0, 1, 1, "raw_gma"),
    ("aec2", "Alternate AEC mode (aec2)", 0, 1, 0, "aec2"),
    ("pclk_div", "DVP PCLK divider (0 = boost)", 0, 63, 0, "pclk_div"),
    ("xclk_mhz", "XCLK MHz (8 = quality; 12+ = faster, noise in dark)", 8, 20, 8, "xclk_mhz"),
    ("clk2x", "Internal 2x clock (CLKRC bit7)", 0, 1, 1, "clk2x"),
    ("clkdiv", "Sensor clock divider (clkdiv)", 0, 7, 0, "clkdiv"),
    # night=1: bật auto-frame-rate + extra lines (0x2D/0x2E) của OV2640 để AEC
    # kéo dài phơi sáng thay vì đẩy gain khi thiếu sáng -> giảm hạt/grain và
    # giảm kích thước JPEG (đo live: gain 49 -> 4-9, JPEG ~50 KB -> ~31 KB).
    # Chỉ có tác dụng khi aec=1; firmware tự ép night=0 khi aec=0.
    ("night", "Night mode / dummy frames", 0, 3, 1, "night"),
    ("banding", "Banding filter (50/60 Hz)", 0, 1, 0, "banding"),
    ("crop_left", "Left", 0, 1600, 0, "crop_left"),
    ("crop_right", "Right", 0, 1600, 1279, "crop_right"),
    ("crop_top", "Top", 0, 1200, 420, "crop_top"),
    ("crop_bottom", "Bottom", 0, 1200, 180, "crop_bottom"),
]

SLIDERS = [
    (name, label, lo, hi, default)
    for name, label, lo, hi, default, _send_key in CFG_PARAMS
    if name in {
        "brightness", "contrast", "saturation", "sharpness", "denoise",
        "ae_level", "gainceiling", "quality", "aec_value", "agc_gain", "fps",
        "clkdiv", "night", "pclk_div", "xclk_mhz",
    }
]

DEFAULTS = {name: default for name, _label, _lo, _hi, default, _send_key in CFG_PARAMS}
SEND_LIMITS = {send_key: (lo, hi) for _name, _label, lo, hi, _default, send_key in CFG_PARAMS}

# Crop (áp trên cửa sổ DSP OV2640 ở ESP32) theo TỌA ĐỘ TUYỆT ĐỐI trên khung
# RAW của resolution: Left < Right, Bottom < Top, mỗi giá trị trong
# [0, width-1] / [0, height-1]. Bottom/Top tính từ ĐÁY khung RAW (trục Y hướng
# lên); tọa độ trên ảnh RAW trước khi xoay hiển thị. Mặc định mới: dải giữa
# Bottom=180, Top=420 (HD 1280x720 -> Left 0, Right 1279, Bottom 180, Top 420
# = 1280×240; XGA 1024x768 -> 0/1023/180/420 = 1024×240; VGA 640x480 ->
# 0/639/180/420 = 640×240); resolution có chiều cao <= 420 (không chứa được
# Top=420, tức 480x320 trở xuống) fallback full khung 0..h-1. Giá trị
# toàn 0 vẫn được firmware/PC coi là full khung. Firmware đặt cửa sổ crop +
# output JPEG nhỏ hơn trên cảm biến (stream đúng vùng crop để giảm byte/frame,
# tăng FPS); PC chỉ xoay + tự phóng to giữ tỉ lệ cho vừa khung landscape
# (prepare_display_frame). Thứ tự hiển thị: Left, Right, Bottom, Top.
CROP_SIDES = [
    ("crop_left",   "Left"),
    ("crop_right",  "Right"),
    ("crop_bottom", "Bottom"),
    ("crop_top",    "Top"),
]


def _default_crop_for_dims(width, height):
    """Mặc định crop (left, right, bottom, top) cho frame RAW WxH.

    Bottom=180, Top=420 khi frame đủ cao (> 420); ví dụ HD 1280x720 ->
    (0, 1279, 180, 420), XGA 1024x768 -> (0, 1023, 180, 420), VGA 640x480 ->
    (0, 639, 180, 420). Frame thấp hơn (480x320 trở xuống) không chứa được dải
    này nên dùng full khung (0, w-1, 0, h-1).
    """
    w = max(1, int(width))
    h = max(1, int(height))
    bottom = int(DEFAULTS["crop_bottom"])
    top = int(DEFAULTS["crop_top"])
    if 0 <= bottom < top <= h - 1:
        return 0, w - 1, bottom, top
    return 0, w - 1, 0, h - 1



CTRL_LINE_MAX = 500        # CTRL_RX_MAX bên firmware là 512
CTRL_IDLE_PING = 5.0       # giây không nhận gì -> gửi PING
CTRL_DEAD_AFTER = 20.0     # giây không nhận gì -> coi như kênh đã chết
VIDEO_STALL_TIMEOUT = 15.0 # giây không có byte nào -> ngắt để ESP32 nối lại
FRAME_QUEUE_MAX = 3

# ---- Khung video có kiểm tra toàn vẹn (firmware gửi) ----
# Mỗi frame trên TCP 1557: [uint32 len][uint32 seq][JPEG]
#   len  = độ dài JPEG (byte), seq = số thứ tự frame tăng dần
#   CRC32 (zlib) tính trên 4 byte seq + JPEG; nếu firmware gửi CRC khác 0 thì
#   client kiểm tra và BỎ frame hỏng thay vì đưa vào MP4 (chống file mp4 hỏng).
# Firmware cũ chỉ gửi [len][JPEG] (không có seq) -> client dò magic JPEG
#   0xFFD8 ở byte đầu payload để nhận diện cả hai định dạng.
VIDEO_HDR_BYTES = 8
JPEG_SOI = b"\xff\xd8"
JPEG_EOI = b"\xff\xd9"
SEQ_WRAP = 0xFFFFFFFF


# ---- Đóng socket an toàn ----
# Một socket có thể bị nhiều thread cùng đóng (thread phiên đang recv, thread
# lịch gọi allow_connections(False), watchdog, thread accept...). Trên Windows,
# gọi shutdown()/close() lần thứ hai trên socket đã đóng cùng đối tượng ->
# WinError 10038 ("An operation was attempted on something that is not a
# socket"); tệ hơn, nếu fd đã bị tái dùng thì close() lần hai có thể đóng nhầm
# socket của kết nối khác. Vì vậy mọi socket đều được đóng qua _close_sock:
# có lock riêng, chỉ shutdown+close ĐÚNG MỘT LẦN, các lần sau bỏ qua.
# Đánh dấu theo id(sock); Python tái dùng id của đối tượng đã bị GC, nên ta
# giữ mọi socket đã đóng trong một dict (socket -> None) để id của nó không
# bao giờ bị tái dùng cho socket mới. Số socket đóng trong cả đời app rất nhỏ
# (vài cái mỗi lần ESP32 nối lại).
_CLOSE_LOCK = threading.Lock()
_CLOSED = {}                # id(sock) -> sock (giữ sống, id không tái dùng)


def _close_sock(sock):
    """Đóng socket đúng một lần (an toàn khi gọi từ nhiều thread / nhiều lần)."""
    if sock is None:
        return
    key = id(sock)
    with _CLOSE_LOCK:
        if key in _CLOSED:
            return
        _CLOSED[key] = sock
    try:
        sock.shutdown(socket.SHUT_RDWR)
    except OSError:
        pass
    try:
        sock.close()
    except OSError:
        pass


def _console_log(text):
    """In log ra console (stdout) kèm timestamp. GUI log (_log/_status)
    vẫn giữ nguyên; hàm này chỉ để nhìn log khi chạy từ terminal."""
    try:
        print(f"[{time.strftime('%H:%M:%S')}] {text}", flush=True)
    except UnicodeEncodeError:
        safe = text.encode(sys.stdout.encoding or "utf-8", errors="replace").decode(
            sys.stdout.encoding or "utf-8")
        print(f"[{time.strftime('%H:%M:%S')}] {safe}", flush=True)
# ---- Cửa sổ ghi theo giờ trong ngày (local time của PC) ----
_TIME_RE = re.compile(r"^\s*(\d{1,2}):(\d{2})\s*$")


def parse_hm(text):
    """'HH:MM' hoặc 'H:MM' -> phút trong ngày (0..1439); None nếu sai."""
    m = _TIME_RE.match(text or "")
    if not m:
        return None
    h, mi = int(m.group(1)), int(m.group(2))
    if h > 23 or mi > 59:
        return None
    return h * 60 + mi


def format_hm(minutes):
    return f"{minutes // 60:02d}:{minutes % 60:02d}"


def window_contains(start, end, now_minutes):
    """Cửa sổ bằng phút trong ngày.

    start == end là 24 giờ (luôn nằm trong). start > end là cửa sổ vượt
    midnight (vd. 23:00-03:00). now_minutes có thể là float (gồm giây).
    """
    if start == end:
        return True
    if start < end:
        return start <= now_minutes < end
    return now_minutes >= start or now_minutes < end


def window_half(start, end, now_minutes):
    """'first'/'second' cho cửa sổ vượt midnight; '' nếu không vượt."""
    if start <= end:
        return ""
    return "first" if now_minutes >= start else "second"


def window_tag(start, end, now_minutes):
    """Nhãn đoạn file theo cửa sổ giờ: vd. 23:00-03:00 -> '23-24' trước
    00:00, '0-3' sau 00:00; 09:00-15:00 -> '9-15'. Dùng để tách file khi
    đổi cửa sổ (hai cửa sổ liền kề cũng có tên khác nhau).
    """
    def _hm(m):
        h, mi = divmod(m, 60)
        return f"{h}" if mi == 0 else f"{h}h{mi:02d}"
    if start <= end:
        return f"{_hm(start)}-{_hm(end)}"
    if now_minutes >= start:
        return f"{start // 60}-24"
    end_h, end_m = divmod(end, 60)
    return f"0-{end_h}" if end_h > 0 else f"00-{end_m:02d}"


# Gửi cấu hình: KHÔNG tự động khi kéo slider — chỉ khi người dùng nhấn nút
# Send, hoặc khi kênh control vừa kết nối/lại kết nối (need_sync). 2 lần gửi
# liên tiếp phải cách nhau ít nhất SEND_MIN_INTERVAL giây.
SEND_MIN_INTERVAL = 1.0

# Lưu cấu hình UI (tham số cảm biến + xử lý ảnh PC) ra JSON để lần mở sau giữ
# nguyên thông số. Có thể ghi đè đường dẫn bằng ESP32CAM_SETTINGS_FILE.
SETTINGS_VERSION = 12       # tăng khi đổi bộ mặc định để bỏ qua/nâng file cấu hình cũ
SETTINGS_FILE = os.environ.get(
    "ESP32CAM_SETTINGS_FILE",
    os.path.join(os.path.dirname(os.path.abspath(__file__)),
                 "record_settings.json"))
SETTINGS_SAVE_DEBOUNCE_MS = 400


def _migrate_settings(data):
    """Chuẩn hoá settings cũ theo version; trả None nếu phải bỏ toàn bộ.

    - < 9: cấu hình cũ sai lệch nhiều (resolution/q/CLAHE/crop...) -> bỏ, dùng
      mặc định mới.
    - 9 -> 10: giữ nguyên crop/xoay/preset người dùng đã chọn, chỉ nâng
      ``night`` từ mặc định cũ 0 lên 1 (auto extra lines giảm gain/nhiễu).
    - 10 -> 11: nâng mức làm nét PC cũ (preset hd/sharpen cũ, hoặc custom
      trùng đúng thông số hd/sharpen cũ) lên bộ lọc mới rõ hơn; giữ nguyên
      crop/xoay/ánh sáng/tương phản/gamma/clahe và mọi thiết lập cảm biến.
    - 11 -> 12: đặt mặc định mới — crop đang full khung cũ (hoặc toàn 0) hoặc
      dải trung gian 320/480 chưa phát hành được đổi sang dải giữa
      Bottom=180/Top=420 (theo resolution hiện tại); preset hd và custom kiểu
      hd cũ (15/25/80, brightness 0/-1, gamma 100) được nâng độ sáng mặc định
      brightness=8, gamma=90 (giữ crop tùy chỉnh, xoay, cảm biến và các thông
      số PC khác).
    """
    if not isinstance(data, dict):
        return None
    try:
        version = int(data.get("version", 1) or 1)
    except (TypeError, ValueError):
        return None
    if version < 9:
        return None
    if version < SETTINGS_VERSION:
        data = dict(data)
        if version < 10:
            sensor = data.get("sensor")
            if isinstance(sensor, dict):
                sensor = dict(sensor)
                try:
                    night = int(sensor.get("night", 0) or 0)
                except (TypeError, ValueError):
                    night = 0
                if night == 0:
                    sensor["night"] = DEFAULTS["night"]
                data["sensor"] = sensor
        if version < 11:
            pc = data.get("pc")
            if isinstance(pc, dict):
                pc = dict(pc)
                flt = data.get("filter")
                new_preset = None
                if flt in ("hd", "sharpen"):
                    new_preset = FILTER_PRESETS[flt]
                else:
                    try:
                        legacy = (int(pc.get("pc_denoise", -1)),
                                  int(pc.get("pc_clarity", -1)),
                                  int(pc.get("pc_sharpen", -1)))
                    except (TypeError, ValueError):
                        legacy = None
                    if legacy == (10, 20, 55):
                        new_preset = FILTER_PRESETS["hd"]
                    elif legacy == (20, 25, 70):
                        new_preset = FILTER_PRESETS["sharpen"]
                if new_preset is not None:
                    for key in ("pc_denoise", "pc_clarity", "pc_sharpen"):
                        pc[key] = int(new_preset[key])
                data["pc"] = pc
        if version < 12:
            sensor = data.get("sensor")
            if isinstance(sensor, dict):
                sensor = dict(sensor)
                try:
                    fs = int(sensor.get("framesize", DEFAULTS["framesize"]))
                except (TypeError, ValueError):
                    fs = DEFAULTS["framesize"]
                width, height = _framesize_shape(fs)
                try:
                    left = int(sensor.get("crop_left", 0) or 0)
                    right = int(sensor.get("crop_right", 0) or 0)
                    bottom = int(sensor.get("crop_bottom", 0) or 0)
                    top = int(sensor.get("crop_top", 0) or 0)
                    edges_full = (left == 0 and right == width - 1)
                    legacy_default = (
                        (left == 0 and right == 0 and
                         bottom == 0 and top == 0) or
                        (edges_full and bottom == 0 and top == height - 1) or
                        # Dải giữa 320/480 từ bản trung gian trước khi chốt
                        # mặc định 180/420 -> nâng tiếp sang mặc định mới.
                        (edges_full and bottom == 320 and top == 480))
                except (TypeError, ValueError):
                    legacy_default = False
                if legacy_default:
                    left, right, bottom, top = _default_crop_for_dims(
                        width, height)
                    sensor["crop_left"] = left
                    sensor["crop_right"] = right
                    sensor["crop_bottom"] = bottom
                    sensor["crop_top"] = top
                data["sensor"] = sensor
            pc = data.get("pc")
            if isinstance(pc, dict):
                pc = dict(pc)
                preset = FILTER_PRESETS["hd"]
                flt = data.get("filter")
                try:
                    trio = (int(pc.get("pc_denoise", -1)),
                            int(pc.get("pc_clarity", -1)),
                            int(pc.get("pc_sharpen", -1)))
                except (TypeError, ValueError):
                    trio = None
                if flt == "hd":
                    for key in ("pc_bright", "pc_contrast", "pc_gamma",
                                "pc_denoise", "pc_clarity", "pc_sharpen",
                                "pc_clahe"):
                        pc[key] = int(preset[key])
                elif trio in ((10, 20, 55), (15, 25, 80)):
                    if trio == (10, 20, 55):
                        for key in ("pc_denoise", "pc_clarity", "pc_sharpen"):
                            pc[key] = int(preset[key])
                    try:
                        old_bright = int(pc.get("pc_bright", 0) or 0)
                        old_gamma = int(pc.get("pc_gamma", 100) or 100)
                    except (TypeError, ValueError):
                        old_bright, old_gamma = 0, 100
                    if old_bright in (0, -1) and old_gamma == 100:
                        pc["pc_bright"] = int(preset["pc_bright"])
                        pc["pc_gamma"] = int(preset["pc_gamma"])
                data["pc"] = pc
        data["version"] = SETTINGS_VERSION
    return data


# --------------------------------------------------------------------------
# Xử lý ảnh phía client
# --------------------------------------------------------------------------
@lru_cache(maxsize=64)
def _unsharp_lut(amount, threshold, limit):
    """LUT 256 mục: độ lớn detail -> phần bổ sung (đã soft-threshold, scale, clip).

    Nhờ làm tròn/clip trước trên bảng 256 mục, toàn bộ unsharp có ngưỡng/limit
    chạy bằng phép toán uint8 SIMD của OpenCV (nhanh hơn nhiều so với tạo các
    mảng int16/float32 trung gian cho từng frame HD).
    """
    m = np.arange(256, dtype=np.float32)
    d = np.maximum(m - float(threshold), 0.0) * float(amount)
    if limit > 0:
        d = np.minimum(d, float(limit))
    return np.clip(np.trunc(d), 0.0, 255.0).astype(np.uint8)


def _unsharp_gray(gray, sigma, amount, threshold=0.0, limit=0.0):
    """Unsharp mask trên ảnh xám (kênh L): làm nét mà không lệch màu.

    threshold > 0: soft-threshold phần chi tiết nhỏ hơn threshold (nhiễu hạt,
    block JPEG) để không khuếch đại nhiễu thành hạt/quầng khi sharpen.
    limit > 0: halo suppression — giới hạn độ lớn của phần detail bổ sung
    (đơn vị cấp xám) để vùng tương phản mạnh không bị quầng trắng/đen.
    """
    blur = cv2.GaussianBlur(gray, (0, 0), sigma)
    if threshold <= 0 and limit <= 0:
        return cv2.addWeighted(gray, 1.0 + amount, blur, -amount, 0)
    # gray - blur: dương thì cộng delta (sáng hơn), âm thì trừ delta (tối
    # hơn); các phép add/subtract uint8 của OpenCV tự bão hoà 0..255.
    delta = cv2.LUT(cv2.absdiff(gray, blur),
                    _unsharp_lut(float(amount), float(threshold),
                                 float(limit)))
    pos_mask = cv2.compare(gray, blur, cv2.CMP_GT)
    neg_mask = cv2.bitwise_not(pos_mask)
    out = cv2.add(gray, cv2.bitwise_and(delta, pos_mask))
    return cv2.subtract(out, cv2.bitwise_and(delta, neg_mask))





def _jpeg_dimensions(data):
    """Đọc nhanh (width, height) từ header JPEG mà không cần giải mã.

    Dùng cho dòng log "Video WxH" khi cửa sổ video đang đóng (không decode)
    hoặc khi frame đầu tiên chưa giải mã xong. Trả None nếu không tìm thấy SOF.
    """
    if not data or len(data) < 10:
        return None
    i = 2
    n = len(data)
    while i + 3 < n:
        if data[i] != 0xFF:
            i += 1
            continue
        marker = data[i + 1]
        if marker == 0xFF:          # byte đệm
            i += 1
            continue
        if marker in (0xD8, 0xD9) or 0xD0 <= marker <= 0xD7:
            i += 2
            continue
        seg_len = (data[i + 2] << 8) | data[i + 3]
        if seg_len < 2:
            return None
        # SOF0..SOF15, trừ DHT (C4), JPG (C8), DAC (CC).
        if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
            if i + 9 <= n:
                h = (data[i + 5] << 8) | data[i + 6]
                w = (data[i + 7] << 8) | data[i + 8]
                if w and h:
                    return w, h
            return None
        i += 2 + seg_len
    return None


def _luma_adjust(frame, clahe=False, gamma_pct=100, clarity=0.0, sharpen=0.0,
                 sharpen_threshold=2.0, sharpen_limit=0.0, sharpen_radius=1.0,
                 sharpen_iters=1, clarity_threshold=0.0, clarity_limit=0.0):
    """Các phép chỉnh độ sáng/độ rõ chỉ tác động kênh L (LAB).

    - gamma < 100%: sáng hơn (không kéo lệch màu như LUT trên cả BGR),
    - CLAHE: cân bằng sáng cục bộ, cứu vùng tối,
    - clarity: unsharp bán kính lớn -> tăng tương phản cục bộ, ảnh "trong" hơn;
      cũng có soft-threshold + limit như sharpen để không khuếch đại nhiễu
      hạt/block và không tạo quầng ở cạnh tương phản mạnh,
    - sharpen: unsharp bán kính nhỏ -> làm nét chi tiết; soft-threshold
      (sharpen_threshold) để không khuếch đại nhiễu hạt/block JPEG, and
      limit (sharpen_limit) để chống halo ở cạnh tương phản mạnh.
    - Nếu sharpen_iters > 1: lặp làm nét (finer detail, ít halo hơn so với
      tăng amount một lần).
    - Thứ tự: clarity (bán kính lớn) trước rồi mới sharpen để nét không bị
      lấm tấm.
    """
    if not clahe and gamma_pct == 100 and clarity <= 0 and sharpen <= 0:
        return frame

    lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
    luma = lab[:, :, 0]
    if gamma_pct != 100:
        luma = cv2.LUT(luma, _pc_gamma_lut(gamma_pct))
    if clahe:
        luma = _pc_clahe().apply(luma)
    if clarity > 0:
        luma = _unsharp_gray(luma, 3.0, clarity,
                             threshold=max(0.0, float(clarity_threshold)),
                             limit=max(0.0, float(clarity_limit)))
    if sharpen > 0:
        for _ in range(max(1, int(sharpen_iters))):
            luma = _unsharp_gray(luma, max(0.3, float(sharpen_radius)), sharpen,
                                 threshold=max(0.0, float(sharpen_threshold)),
                                 limit=max(0.0, float(sharpen_limit)))
    lab[:, :, 0] = luma
    return cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)


# --------------------------------------------------------------------------
# Xử lý ảnh phía PC (preset ghi vào tham số, sau đó chạy một pipeline duy nhất)
# --------------------------------------------------------------------------
@lru_cache(maxsize=64)
def _pc_gamma_lut(gamma_pct):
    """LUT gamma: <100% sáng hơn, >100% tối hơn, 100% = nguyên bản."""
    exponent = gamma_pct / 100.0
    return np.round(255.0 * (np.arange(256, dtype=np.float32) / 255.0)
                    ** exponent).astype(np.uint8)


@lru_cache(maxsize=64)
def _pc_bright_contrast_lut(bright, contrast):
    """LUT sáng/tương phản: contrast xoay quanh điểm xám 128 (không kéo
    tối/sáng cả ảnh như alpha*x), cộng thêm brightness, kẹp 0..255."""
    alpha = contrast / 100.0
    x = np.arange(256, dtype=np.float32)
    y = alpha * (x - 128.0) + 128.0 + float(bright)
    return np.clip(np.round(y), 0, 255).astype(np.uint8)


@lru_cache(maxsize=4)
def _pc_clahe():
    return cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))


@lru_cache(maxsize=1)
def _temporal_kernel():
    return np.ones((3, 3), dtype=np.uint8)


_TEMPORAL_MAX_GAP = 1.5     # giây: mất frame lâu hơn thì không trộn frame cũ


def _denoise_planes(y, cr, cb, denoise):
    """Khử nhiễu trên 3 mặt phẳng YCrCb (dùng chung cho _denoise_color và
    pipeline gộp apply_pc_image).

    - Y: bilateral giữ cạnh, tăng dần theo denoise; d=3 cho mức nhẹ/vừa,
      d=5 khi denoise > 35 để làm sạch nhiễu hạt gain cao.
    - Cr/Cb: Gaussian mạnh hơn trước (nhiễu màu đốm hồng/xanh của OV2640 ở
      gain cao rất khó chịu; mắt người nhạy với luma hơn nên hy sinh chroma).
    """
    dn = max(0, min(100, int(denoise)))
    if dn <= 0:
        return y, cr, cb
    d = 5 if dn > 35 else 3
    sigma_color = int(6 + dn * 0.45)   # dn=10 -> 10; 40 -> 24; 100 -> 51
    y = cv2.bilateralFilter(y, d, sigma_color, 8)
    sigma = 0.9 + dn / 35.0            # dn=10 -> 1.19; 40 -> 2.04; 100 -> 3.76
    cr = cv2.GaussianBlur(cr, (0, 0), sigma)
    cb = cv2.GaussianBlur(cb, (0, 0), sigma)
    return y, cr, cb


def _temporal_blend_ycc(y_raw, y, cr, cb, state, denoise, now=None):
    """Khử nhiễu theo thời gian (temporal IIR) có phát hiện chuyển động.

    Camera tĩnh + nguồn nhiễu hạt ngẫu nhiên: trộn frame đã khử nhiễu với frame
    trước (trọng số ~0.25..0.55 cho Y, mạnh hơn cho Cr/Cb) làm giảm nhiễu đáng
    kể mà gần như không tốn thêm CPU. Vùng có chuyển động (|Y - Y_prev| sau
    blur > ngưỡng) được copy nguyên từ frame hiện tại (kèm dilate 1 px) để
    không bị bóng/ghost.

    state là dict thay đổi tại chỗ, lưu YCrCb trước bước chỉnh sáng/gamma/
    sharpen để các tham số đó vẫn áp dụng đúng sau khi trộn.
    """
    if not isinstance(state, dict):
        return y, cr, cb
    dn = max(0, min(100, int(denoise)))
    if dn <= 0:
        state.clear()
        return y, cr, cb
    if not hasattr(cv2, "absdiff"):
        return y, cr, cb
    if now is None:
        now = time.monotonic()
    prev_y = state.get("y")
    prev_cr = state.get("cr")
    prev_cb = state.get("cb")
    prev_t = state.get("t", 0.0)
    shape_ok = (prev_y is not None and prev_y.shape == y.shape and
                prev_cr is not None and prev_cr.shape == cr.shape and
                prev_cb is not None and prev_cb.shape == cb.shape)
    if shape_ok and 0.0 <= (now - prev_t) <= _TEMPORAL_MAX_GAP:
        strength_y = min(0.65, 0.32 + dn * 0.0035)
        strength_c = min(0.78, 0.40 + dn * 0.0038)
        threshold = 12.0 + dn * 0.08
        # So sánh Y đã khử nhiễu (không phải raw) để nhiễu hạt không làm
        # mask tưởng là chuyển động và tắt temporal ở đúng vùng cần làm sạch.
        diff = cv2.absdiff(y, prev_y)
        diff = cv2.GaussianBlur(diff, (3, 3), 0)
        mask = cv2.threshold(diff, threshold, 255, cv2.THRESH_BINARY)[1]
        if cv2.countNonZero(mask):
            mask = cv2.dilate(mask, _temporal_kernel())
        else:
            mask = None
        y_cur, cr_cur, cb_cur = y, cr, cb
        y = cv2.addWeighted(y_cur, 1.0 - strength_y, prev_y, strength_y, 0)
        cr = cv2.addWeighted(cr_cur, 1.0 - strength_c, prev_cr, strength_c, 0)
        cb = cv2.addWeighted(cb_cur, 1.0 - strength_c, prev_cb, strength_c, 0)
        if mask is not None:
            cv2.copyTo(y_cur, mask, y)
            cv2.copyTo(cr_cur, mask, cr)
            cv2.copyTo(cb_cur, mask, cb)
    state["y"] = y.copy()
    state["cr"] = cr.copy()
    state["cb"] = cb.copy()
    state["t"] = now
    return y, cr, cb


def _denoise_color(img, denoise):
    """Khử nhiễu giữ cạnh theo YCrCb (nhiễu màu và nhiễu sáng khác nhau).

    - Kênh Y: bilateral (giữ mép, làm phẳng nhiễu hạt).
    - Kênh Cr/Cb: Gaussian blur (nhiễu chroma của OV2640 khi gain cao là đốm
      màu hồng/xanh tần số thấp, rất khó chịu khi xem — làm mờ mạnh hơn kênh Y
      mà không làm mất chi tiết vì mắt người nhận chi tiết từ luma).
    denoise 0..100: 0 = không đổi; càng lớn càng mạnh.
    """
    dn = max(0, min(100, int(denoise)))
    if dn <= 0:
        return img
    ycrcb = cv2.cvtColor(img, cv2.COLOR_BGR2YCrCb)
    y, cr, cb = cv2.split(ycrcb)
    y, cr, cb = _denoise_planes(y, cr, cb, dn)
    return cv2.cvtColor(cv2.merge([y, cr, cb]), cv2.COLOR_YCrCb2BGR)


# ---- Ưu tiên chi tiết vùng giữa ảnh ----
# Clarity + sharpen đầy đủ ở giữa (mask 255); giảm mượt còn ~35% ở mép/góc.
# Ống kính 160° bị mờ/méo ở rìa nên tăng nét mạnh ở rìa chỉ khuếch đại nhiễu
# JPEG/quầng; dồn chi tiết vào giữa giữ chủ thể nét mà rìa vẫn sạch.
_CENTER_EDGE_WEIGHT = 0.35
_CENTER_FULL_RADIUS = 0.40
_CENTER_FALLOFF_RADIUS = 1.10


@lru_cache(maxsize=8)
def _center_detail_masks(height, width):
    """Cặp trọng số float32 (giữa, mép) cho cv2.blendLinear.

    Bán kính chuẩn hoá theo nửa rộng/nửa cao (elip) nên với khung 1280×400
    vùng giữa đầy đủ là elip ~512×160 px, rồi giảm mượt tới mép; gốc ảnh còn
    35% cường độ clarity/sharpen. Cache theo kích thước frame để không tạo lại
    mask mỗi frame.
    """
    h = max(1, int(height))
    w = max(1, int(width))
    yy = np.linspace(-1.0, 1.0, h, dtype=np.float32)[:, None]
    xx = np.linspace(-1.0, 1.0, w, dtype=np.float32)[None, :]
    radius = np.sqrt(xx * xx + yy * yy)
    t = np.clip((radius - _CENTER_FULL_RADIUS) /
                (_CENTER_FALLOFF_RADIUS - _CENTER_FULL_RADIUS), 0.0, 1.0)
    t = t * t * (3.0 - 2.0 * t)      # smoothstep: không thấy đường chuyển
    center = (1.0 - (1.0 - _CENTER_EDGE_WEIGHT) * t).astype(np.float32)
    return center, (1.0 - center).astype(np.float32)


def _center_detail_mask(height, width):
    """Mask uint8 (H, W) để kiểm tra/trực quan: 255 giữa, ~89 mép/góc."""
    center, _ = _center_detail_masks(height, width)
    return np.round(center * 255.0).astype(np.uint8)


def _blend_center_detail(base, enhanced, masks):
    """Trộn base/enhanced theo cặp trọng số float32 bằng SIMD (0.6 ms HD)."""
    center, edge = masks
    if hasattr(cv2, "blendLinear"):
        return cv2.blendLinear(base, enhanced, edge, center)
    center_u8 = np.round(center * 255.0).astype(np.uint8)
    edge_u8 = cv2.bitwise_not(center_u8)
    return cv2.add(cv2.multiply(enhanced, center_u8, scale=1.0 / 255.0),
                   cv2.multiply(base, edge_u8, scale=1.0 / 255.0))


def apply_pc_image(frame, p, temporal=None):
    """Pipeline xử lý phía PC. p là dict các tham số pc_* (xem PC_SLIDERS).

    Thứ tự: crop mép ống kính -> khử nhiễu giữ cạnh (YCrCb: bilateral Y +
    blur Cr/Cb) -> temporal khử nhiễu theo thời gian (nếu temporal là dict) ->
    sáng/tương phản -> gamma + CLAHE + clarity + sharpen (trên kênh Y) ->
    trộn clarity/sharpen theo mask ưu tiên giữa ảnh (giữa 100%, mép ~35%).

    Gộp toàn bộ trong một lần chuyển BGR <-> YCrCb thay vì YCrCb rồi LAB
    (tiết kiệm ~2 lần convert/frame HD, đủ chỗ cho temporal + denoise mạnh hơn
    mà FPS không giảm). Denoise chạy trước khi tăng sáng để không khuếch đại
    nhiễu; sharpen chạy cuối để không bị các bước sau làm mờ lại.
    temporal=None giữ nguyên hành vi thuần ảnh (dùng cho test/ghi MP4).
    """
    if frame is None:
        return frame

    try:
        img = frame

        # Kẹp mọi tham số vào miền slider (chống giá trị rác từ settings/UI)
        crop = max(0, min(20, int(p.get("pc_crop", 0))))
        denoise = max(0, min(100, int(p.get("pc_denoise", 0))))
        bright = max(-64, min(64, int(p.get("pc_bright", 0))))
        contrast = max(50, min(200, int(p.get("pc_contrast", 100))))
        gamma_pct = max(40, min(250, int(p.get("pc_gamma", 100))))
        clarity = max(0, min(100, int(p.get("pc_clarity", 0))))
        sharpen = max(0, min(150, int(p.get("pc_sharpen", 0))))
        clahe_on = bool(int(p.get("pc_clahe", 0)))

        # 1. Cắt viền: ống kính 160° làm mép phóng đại + méo barrel nặng
        if crop > 0:
            h, w = img.shape[:2]
            cut = int(min(h, w) * crop / 200)   # % tính trên TỪNG phía
            if cut > 0 and h - 2 * cut > 0 and w - 2 * cut > 0:
                img = img[cut:h - cut, cut:w - cut]

        # 2. Một lần chuyển sang YCrCb cho cả denoise + chỉnh sáng/nét.
        need_ycc = (denoise > 0 or bright != 0 or contrast != 100 or
                    gamma_pct != 100 or clahe_on or clarity > 0 or sharpen > 0)
        if not need_ycc:
            if isinstance(temporal, dict):
                temporal.clear()
            return img
        ycrcb = cv2.cvtColor(img, cv2.COLOR_BGR2YCrCb)
        y, cr, cb = cv2.split(ycrcb)
        y_raw = y
        if denoise > 0:
            y, cr, cb = _denoise_planes(y, cr, cb, denoise)
            if isinstance(temporal, dict):
                y, cr, cb = _temporal_blend_ycc(
                    y_raw, y, cr, cb, temporal, denoise)
        elif isinstance(temporal, dict):
            temporal.clear()
        if bright != 0 or contrast != 100:
            y = cv2.LUT(y, _pc_bright_contrast_lut(bright, contrast))
        sharpen_threshold = 2.0 + denoise / 50.0
        sharpen_limit = 16.0 + 24.0 * (sharpen / 100.0)
        clarity_threshold = 2.0 + denoise / 50.0
        clarity_limit = 12.0 + 12.0 * (clarity / 100.0)
        iters = 2 if sharpen > 100 else 1
        if gamma_pct != 100:
            y = cv2.LUT(y, _pc_gamma_lut(gamma_pct))
        if clahe_on:
            y = _pc_clahe().apply(y)
        y_detail_base = y
        if clarity > 0:
            y = _unsharp_gray(y, 3.0, clarity / 100.0 * 1.2,
                              threshold=max(0.0, float(clarity_threshold)),
                              limit=max(0.0, float(clarity_limit)))
        if sharpen > 0:
            amount = sharpen / 100.0 * 1.25 / (1.6 if iters > 1 else 1.0)
            for _ in range(iters):
                y = _unsharp_gray(
                    y, 0.9 if iters > 1 else 1.0, amount,
                    threshold=max(0.0, float(sharpen_threshold) +
                                  (0.8 if iters > 1 else 0.0)),
                    limit=max(0.0, float(sharpen_limit)))
        if clarity > 0 or sharpen > 0:
            y = _blend_center_detail(
                y_detail_base, y,
                _center_detail_masks(y.shape[0], y.shape[1]))
        return cv2.cvtColor(cv2.merge([y, cr, cb]), cv2.COLOR_YCrCb2BGR)
    except cv2.error:
        return frame          # lỗi xử lý -> trả ảnh gốc, không làm chết UI


# --------------------------------------------------------------------------
# Hiển thị: xoay khung hình + tự phóng to vùng crop giữ đúng tỉ lệ
# --------------------------------------------------------------------------
def _choose_record_fps(measured_fps, target_fps):
    """Chọn FPS ghi MP4 theo FPS đo thực tế (1..30), có fallback target.

    Không dùng ngưỡng cũ ``measured >= 5``: HD mặc định trên link yếu chỉ
    ~3 fps, nếu rơi về target 20 thì file phát nhanh gấp ~6 lần. Chỉ fallback
    target khi chưa đo được FPS (<= 0) hoặc giá trị không hợp lệ.
    """
    try:
        target = int(round(float(target_fps)))
    except (TypeError, ValueError):
        target = 15
    target = max(1, min(30, target))
    try:
        measured = float(measured_fps)
    except (TypeError, ValueError):
        measured = 0.0
    if not (measured > 0.0):
        return target
    return max(1, min(30, int(round(measured))))


def _rotate_view(frame, rotate_deg):
    """Xoay hiển thị theo chiều kim đồng hồ (0/90/180/270 độ)."""
    try:
        deg = int(rotate_deg) % 360
    except (TypeError, ValueError):
        deg = 0
    if deg == 90:
        return cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
    if deg == 180:
        return cv2.rotate(frame, cv2.ROTATE_180)
    if deg == 270:
        return cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
    return frame


def _framesize_shape(fs):
    """(width, height) của framesize_t (tra bảng FRAME_SIZES của PC)."""
    try:
        fs = int(fs)
    except (TypeError, ValueError):
        fs = DEFAULTS["framesize"]
    if 0 <= fs < len(FRAME_SIZES):
        try:
            w_s, h_s = FRAME_SIZES[fs][0].split()[0].split("x")
            return int(w_s), int(h_s)
        except ValueError:
            pass
    return 1280, 720


def _framesize_dims(params):
    """(width, height) của resolution đang chọn trong params (framesize_t)."""
    try:
        fs = int((params or {}).get("framesize", DEFAULTS["framesize"]))
    except (TypeError, ValueError):
        fs = DEFAULTS["framesize"]
    if 0 <= fs < len(FRAME_SIZES):
        return _framesize_shape(fs)
    return None


# Bảng tỷ lệ gốc OV2640 (ratio_table trong ov2640_settings.h của esp32-camera):
# (offset_x, offset_y, max_x, max_y) trong không gian UXGA 1600x1200.
_OV2640_RATIO_TABLE = (
    (0, 0, 1600, 1200),      # 4x3
    (8, 72, 1584, 1056),     # 3x2
    (0, 100, 1600, 1000),    # 16x10
    (0, 120, 1600, 960),     # 5x3
    (0, 150, 1600, 900),     # 16x9
    (2, 258, 1596, 684),     # 21x9
    (50, 0, 1500, 1200),     # 5x4
    (200, 0, 1200, 1200),    # 1x1
    (462, 0, 676, 1200),     # 9x16
)
# aspect_ratio_t của driver cho từng framesize_t (resolution[] trong sensor.c)
_FRAMESIZE_ASPECT = (7, 0, 7, 6, 0, 7, 0, 7, 0, 1, 0, 0, 0, 4, 6, 0)


def _crop_round_div(num, den):
    if den <= 0:
        return 0
    if num >= 0:
        return (num + den // 2) // den
    return -((-num + den // 2) // den)


def _sanitize_crop(W, H, left, right, bottom, top):
    """Kẹp + sửa cặp crop giống cam_config_sanitize() của firmware.

    Trả về (left, right, bottom, top) trong không gian RAW WxH; cả 4 = 0
    tương thích client cũ được coi là full khung.
    """
    try:
        left = max(0, min(W - 1, int(left)))
        right = max(0, min(W - 1, int(right)))
        bottom = max(0, min(H - 1, int(bottom)))
        top = max(0, min(H - 1, int(top)))
    except (TypeError, ValueError):
        return 0, W - 1, 0, H - 1
    if left == 0 and right == 0 and bottom == 0 and top == 0:
        return 0, W - 1, 0, H - 1

    def _pair(a, b, lim):
        if lim <= 0:
            return 0, 0
        if a >= b:
            if b > 0:
                a = b - 1
            else:
                a, b = 0, 1
        return a, b

    left, right = _pair(left, right, W - 1)
    bottom, top = _pair(bottom, top, H - 1)
    return left, right, bottom, top


def sensor_crop_window(fs, left, right, bottom, top):
    """Mô phỏng ov2640_crop_geometry() của firmware: cửa sổ sensor + output.

    Trả về dict {out_w, out_h, win_w, win_h, off_x, off_y, mode, full}.
    Output JPEG OV2640 thực tế theo block 16x8 px: firmware làm tròn xuống
    out_w bội 16, out_h bội 8, tối thiểu 96x96 (cửa sổ nhỏ hơn cho thấy sensor
    không trả frame) và lấy cửa sổ sensor bội 4 px luôn >= output (DSP OV2640
    không upscale). Dùng cho readout GUI và kiểm thử đồng bộ C/Python.
    """
    try:
        fs = int(fs)
    except (TypeError, ValueError):
        fs = DEFAULTS["framesize"]
    if not (0 <= fs < len(_FRAMESIZE_ASPECT)):
        fs = DEFAULTS["framesize"]
    W, H = _framesize_shape(fs)
    ar = _FRAMESIZE_ASPECT[fs] if 0 <= fs < len(_FRAMESIZE_ASPECT) else 0
    if not (0 <= ar < len(_OV2640_RATIO_TABLE)):
        ar = 0

    if fs <= 8:              # FRAMESIZE_CIF
        mode, div = 2, 4
    elif fs <= 11:           # FRAMESIZE_SVGA
        mode, div = 1, 2
    else:
        mode, div = 0, 1

    rx, ry, rw, rh = _OV2640_RATIO_TABLE[ar]
    base_ox, base_oy = int(rx / div), int(ry / div)   # C int division
    base_w, base_h = int(rw / div), int(rh / div)
    if mode == 2 and base_h > 296:
        base_h = 296
    base_hreg = max(1, base_w // 4)
    base_vreg = max(1, base_h // 4)
    base_win_w, base_win_h = base_hreg * 4, base_vreg * 4
    full_wreg, full_hreg = max(1, W // 4), max(1, H // 4)

    left, right, bottom, top = _sanitize_crop(
        W, H, left, right, bottom, top)
    full = (left == 0 and right == W - 1 and
            bottom == 0 and top == H - 1)
    if full:
        whr, wvr = base_hreg, base_vreg
        off_x, off_y = base_ox, base_oy
        owr, ohr = full_wreg, full_hreg
    else:
        span_x = max(1, right - left + 1)
        span_y = max(1, top - bottom + 1)
        max_ow = max(16, (W // 16) * 16)
        max_oh = max(8, (H // 8) * 8)
        out_w = min(max_ow, (span_x // 16) * 16)
        out_h = min(max_oh, (span_y // 8) * 8)
        min_ow = 96 if max_ow >= 96 else max_ow
        min_oh = 96 if max_oh >= 96 else max_oh
        out_w = max(min_ow, out_w)
        out_h = max(min_oh, out_h)
        owr = max(1, out_w // 4)
        ohr = max(1, out_h // 4)
        owr = min(full_wreg, owr)
        ohr = min(full_hreg, ohr)
        whr = _crop_round_div(owr * base_win_w, W)
        wvr = _crop_round_div(ohr * base_win_h, H)
        whr = min(base_hreg, max(owr, whr))
        wvr = min(base_vreg, max(ohr, wvr))
        num_x = (2 * W * base_ox + (left + right + 1) * base_win_w
                 - whr * 4 * W)
        off_x = _crop_round_div(num_x, 2 * W)
        y_sum = 2 * H - 1 - top - bottom
        num_y = (2 * H * base_oy + y_sum * base_win_h - wvr * 4 * H)
        off_y = _crop_round_div(num_y, 2 * H)
        max_off_x = base_ox + base_win_w - whr * 4
        max_off_y = base_oy + base_win_h - wvr * 4
        max_off_x = max(base_ox, max_off_x)
        max_off_y = max(base_oy, max_off_y)
        off_x = max(base_ox, min(max_off_x, off_x))
        off_y = max(base_oy, min(max_off_y, off_y))

    return {
        "out_w": owr * 4, "out_h": ohr * 4,
        "win_w": whr * 4, "win_h": wvr * 4,
        "off_x": off_x, "off_y": off_y,
        "mode": mode, "full": full,
    }


def prepare_display_frame(frame, params, rotate_deg, crop_enabled=True):
    """Xoay frame (firmware đã crop ở cảm biến) + đưa về khung landscape cố định.

    Crop Left/Right/Bottom/Top được firmware áp lên cửa sổ DSP OV2640 nên frame
    nhận về đã đúng kích thước vùng crop (vd 400x300 thay vì 1280x720). PC
    KHÔNG cắt lại theo params (tránh crop 2 lần):
      1) xoay ảnh theo view_rotate (90 = CW -> nội dung thẳng đứng),
      2) phóng to/thu nhỏ ĐỒNG ĐỀU (contain) để vừa chiều rộng HOẶC chiều cao
         của khung landscape gốc (resolution đang chọn, vd 1280x720), phần dư
         để đen và căn giữa — không kéo giãn lệch trục.
    crop_enabled được giữ trong chữ ký để tương thích (crop do firmware xử lý).
    """
    if frame is None:
        return frame
    frm_h, frm_w = frame.shape[:2]
    res = _framesize_dims(params)
    if res is None:
        res_w, res_h = frm_w, frm_h
    else:
        res_w, res_h = res

    img = _rotate_view(frame, rotate_deg)
    ih, iw = img.shape[:2]

    # Khung hiển thị luôn landscape theo resolution gốc (vd 1280x720).
    canvas = np.zeros((res_h, res_w, 3), dtype=frame.dtype)
    if iw <= 0 or ih <= 0:
        return canvas

    # Contain: scale đồng đều = min(hệ số vừa rộng, hệ số vừa cao) -> frame
    # crop nhỏ hơn resolution được phóng to vừa khung mà không méo.
    scale = min(res_w / float(iw), res_h / float(ih))
    tw = min(res_w, max(1, int(round(iw * scale))))
    th = min(res_h, max(1, int(round(ih * scale))))
    interp = cv2.INTER_AREA if (tw < iw or th < ih) else cv2.INTER_CUBIC
    resized = cv2.resize(img, (tw, th), interpolation=interp)
    x0 = (res_w - tw) // 2
    y0 = (res_h - th) // 2
    canvas[y0:y0 + th, x0:x0 + tw] = resized
    return canvas


# --------------------------------------------------------------------------
# Tầng mạng: UDP discovery + TCP video + TCP control
# --------------------------------------------------------------------------
def _recv_exact_into(conn, n):
    """Đọc đúng n byte. Cấp phát một lần rồi recv_into: không `+=` từng mẩu,
    không copy `bytes(buf)` — mỗi frame JPEG vài chục KB nên đỡ 2 lần copy."""
    buf = bytearray(n)
    view = memoryview(buf)
    got = 0
    while got < n:
        try:
            r = conn.recv_into(view[got:], n - got)
        except (BlockingIOError, InterruptedError):
            continue
        if r == 0:
            view.release()
            return None
        got += r
    view.release()
    return buf


class _StreamReader:
    """Đọc header khung [len][seq][JPEG] từ socket, giữ lại byte dư.

    Firmware gửi `AUTH_OK\\n` rồi bắn frame ngay; hai thứ này có thể nằm chung
    MỘT TCP segment. Nếu bỏ phần dư sau '\\n' thì header bị lệch -> đọc
    ra kích thước rác rồi ngắt kết nối oan. Reader này mang phần dư đó sang
    lượt đọc frame đầu tiên.
    """

    def __init__(self, conn, carry=b""):
        self.conn = conn
        self.carry = bytearray(carry)

    def read(self, n):
        if not self.carry:
            return _recv_exact_into(self.conn, n)      # đường nhanh
        if len(self.carry) >= n:
            out = bytes(self.carry[:n])
            del self.carry[:n]
            return out
        head = bytes(self.carry)
        self.carry = bytearray()
        rest = _recv_exact_into(self.conn, n - len(head))
        if rest is None:
            return None
        return head + rest

    def peek(self, n):
        """Đọc n byte nhưng không tiêu thụ (dùng để dò magic khung)."""
        if len(self.carry) >= n:
            return bytes(self.carry[:n])
        need = n - len(self.carry)
        rest = _recv_exact_into(self.conn, need)
        if rest is None:
            return None
        self.carry += rest
        return bytes(self.carry[:n])


class CameraLink:
    def __init__(self, status_cb):
        self.frames = queue.Queue(maxsize=FRAME_QUEUE_MAX)
        self.status_cb = status_cb        # callback(text) cập nhật thanh trạng thái
        self.ctrl_sock = None
        self.ctrl_lock = threading.Lock()
        self.video_conn = None          # socket video phiên hiện tại (để đóng khi ngoài lịch)
        self.video_conn_lock = threading.Lock()
        self.video_connected = False
        self.esp_ip = None           # IP ESP32 đã quét/accept (để lưu và hiển thị)
        self.ctrl_connected = False
        self.need_sync = False        # True khi cần đẩy lại toàn bộ tham số
        self.on_ctrl_line = None      # callback(text) cho mỗi dòng ESP32 trả về
        self.last_ctrl_rx = 0.0       # thời điểm NHẬN dữ liệu cuối trên kênh 1558
        self.last_ctrl_tx = 0.0       # thời điểm GỬI lệnh cuối (để nhịp PING)
        self._ping_sent = 0.0
        # Cổng kết nối ESP32: True = cho phép kết nối/nghe cổng; False = đóng
        # kết nối và ngừng nghe (khi lịch giờ tắt và ngoài khung giờ) để tiết
        # kiệm năng lượng (ESP32 không thể nối, ngừng gửi video).
        self._conn_event = threading.Event()
        self._conn_event.set()        # mặc định cho phép kết nối
        self._conn_lock = threading.Lock()   # bảo vệ việc bật/tắt cổng kết nối

    # -- tiện ích --
    def _status(self, text):
        _console_log(text)
        if self.status_cb:
            try:
                self.status_cb(text)
            except Exception:       # callback lỗi không được làm chết thread mạng
                pass

    def ctrl_idle_seconds(self):
        return time.time() - self.last_ctrl_rx if self.last_ctrl_rx else 1e9

    def ctrl_abort(self):
        """Đóng kênh điều khiển khi nghi đã chết (ESP32 mất điện / mất WiFi)."""
        with self.ctrl_lock:
            sock, self.ctrl_sock = self.ctrl_sock, None
            self.ctrl_connected = False
        _close_sock(sock)

    def allow_connections(self, allowed: bool):
        """Cho phép / chặn kết nối ESP32 (video + điều khiển).

        allowed = False: đóng phiên hiện tại và ngừng nghe cổng -> ESP32 không
        thể nối, ngừng gửi video (tiết kiệm năng lượng). allowed = True: mở
        lại cổng để ESP32 kết nối trở lại.
        """
        with self._conn_lock:
            if allowed:
                self._conn_event.set()
            else:
                self._conn_event.clear()
                self._close_connections()

    def _close_connections(self):
        """Đóng ngay phiên video và điều khiển hiện tại (ngoài lịch giờ)."""
        with self.video_conn_lock:
            sock = self.video_conn
            self.video_conn = None
            self.video_connected = False
        _close_sock(sock)
        self._clear_frames()
        self.ctrl_abort()

    def _clear_frames(self):
        """Bỏ mọi frame còn trong queue (đổi phiên video hoặc mất kết nối).

        Queue dùng chung cho mọi phiên nên phải xoá khi bắt đầu phiên mới:
        frame của phiên cũ có thể có kích thước/cấu hình khác và làm hỏng
        ảnh hiển thị hoặc file MP4 nếu bị trộn với phiên mới.
        """
        try:
            while True:
                self.frames.get_nowait()
        except queue.Empty:
            pass

    @staticmethod
    def _get_local_ip():
        s = None
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("8.8.8.8", 80))
            return s.getsockname()[0]
        except OSError:
            return "127.0.0.1"
        finally:
            _close_sock(s)

    @staticmethod
    def _recv_exact(conn, n):
        return _recv_exact_into(conn, n)

    def start(self):
        threading.Thread(target=self._udp_scan, daemon=True).start()
        threading.Thread(target=self._udp_discovery, daemon=True).start()
        threading.Thread(target=self._video_server, daemon=True).start()
        threading.Thread(target=self._ctrl_server, daemon=True).start()

    # -- Quét IP ESP32 qua UDP broadcast "ESP32 <ip> <port>" (fw gửi mỗi 5 s) --
    # Lỗi socket (đổi mạng, Windows reset bind...) -> mở lại sau 5 s thay vì
    # để thread chết hẳn (khi đó UI không bao giờ biết IP ESP32 nữa).
    def _udp_scan(self):
        while True:
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind(("0.0.0.0", 5006))
                sock.settimeout(1.0)
                self._status("UDP scan :5006 — đang tìm ESP32...")
                while True:
                    try:
                        data, addr = sock.recvfrom(128)
                    except socket.timeout:
                        continue
                    text = data.decode(errors="ignore").strip()
                    if text.startswith("ESP32 "):
                        parts = text.split()
                        if len(parts) >= 2:
                            ip = parts[1]
                            if ip != self.esp_ip:
                                self.esp_ip = ip
                                self._status(f"Quét được ESP32 IP: {ip}")
            except OSError as exc:
                self._status(f"UDP scan error: {exc} — retrying in 5 s")
                time.sleep(5.0)
            finally:
                _close_sock(sock)

    # -- 1. UDP discovery: trả lời "KEY-IP <ip>" cho ESP32 + announcement định kỳ --
    def _udp_discovery(self):
        local_ip = self._get_local_ip()
        while True:
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
                sock.bind(("0.0.0.0", UDP_BROADCAST_PORT))
                sock.settimeout(1.0)
                self._status(f"UDP discovery :{UDP_BROADCAST_PORT} — IP server {local_ip}")

                last_announce = 0.0
                last_ip_check = time.time()
                while True:
                    try:
                        data, addr = sock.recvfrom(1024)
                    except socket.timeout:
                        data = None
                    except OSError as exc:
                        self._status(f"UDP discovery error: {exc}")
                        time.sleep(1.0)
                        break

                    if data and data.startswith(b"DISCOVER_SERVER"):
                        # Chọn IP trên đúng interface hướng về ESP32 — quan
                        # trọng khi PC có nhiều NIC/VPN (trick 8.8.8.8 có thể
                        # trả IP của interface khác -> ESP32 không tới được).
                        reply_ip = local_ip
                        tmp = None
                        try:
                            tmp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                            tmp.connect(addr)
                            reply_ip = tmp.getsockname()[0]
                        except OSError:
                            pass
                        finally:
                            _close_sock(tmp)
                        try:
                            sock.sendto(f"KEY-IP {reply_ip}".encode(), addr)
                        except OSError:
                            continue
                        self._status(f"ESP32 {addr[0]} requested IP; replied with {reply_ip}")

                    # Announcement định kỳ: ESP32 broadcast DISCOVER_SERVER có
                    # thể bị router (AP isolation) chặn, nhưng gói broadcast
                    # chiều PC -> ESP32 thường vẫn qua được. ESP32 lấy IP từ
                    # địa chỉ NGUỒN của gói nên nội dung IP ở đây chỉ để log.
                    now = time.time()
                    if now - last_announce >= 2.0:
                        last_announce = now
                        msg = f"KEY-IP {local_ip}".encode()
                        try:
                            sock.sendto(msg, ("255.255.255.255", UDP_BROADCAST_PORT))
                        except OSError:
                            pass
                        # AP isolation thường chặn broadcast/unicast lạ, nhưng
                        # unicast tới IP ESP32 đã biết thường vẫn qua được ->
                        # gửi thêm unicast để ESP32 bắt được ngay cả khi
                        # broadcast bị router chặn.
                        esp_ip = self.esp_ip
                        if esp_ip and esp_ip != "0.0.0.0":
                            try:
                                sock.sendto(msg, (esp_ip, UDP_BROADCAST_PORT))
                            except OSError:
                                pass

                    # IP máy có thể đổi (chuyển Wi-Fi, bật/tắt VPN, cắm dây...).
                    # Cập nhật định kỳ để KEY-IP luôn trỏ đúng interface mà
                    # ESP32 tới được, thay vì giữ IP lúc mở app.
                    if now - last_ip_check >= 30.0:
                        last_ip_check = now
                        new_ip = self._get_local_ip()
                        if new_ip and new_ip != local_ip:
                            local_ip = new_ip
                            self._status(f"UDP discovery: IP server đổi thành {local_ip}")
            except OSError as exc:
                self._status(f"Cannot open UDP port {UDP_BROADCAST_PORT}: {exc} "
                             f"— retrying in 5 s")
                time.sleep(5.0)
            finally:
                _close_sock(sock)

    # -- 2. TCP video --
    def _video_server(self):
        while True:
            # Chờ cổng kết nối được mở (trong khung giờ lịch, hoặc lịch tắt).
            if not self._conn_event.wait(timeout=1.0):
                continue
            srv = None
            try:
                srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                srv.bind((SERVER_IP, SERVER_PORT))
                srv.listen(1)
                srv.settimeout(1.0)      # chờ kết nối, định kỳ đánh giá lại cổng kết nối
                self._status(f"Waiting for video on port {SERVER_PORT}...")
            except OSError as exc:
                self._status(f"Cannot open video port {SERVER_PORT}: {exc} "
                             f"(is another program using it?) — retrying in 5 s")
                _close_sock(srv)
                time.sleep(5.0)
                continue

            while self._conn_event.is_set():
                try:
                    conn, addr = srv.accept()
                except socket.timeout:
                    continue             # hết thời gian chờ -> kiểm tra lại cổng kết nối
                except OSError as exc:
                    self._status(f"Video accept error: {exc}")
                    break
                threading.Thread(target=self._video_session, args=(conn, addr),
                                 daemon=True).start()

            _close_sock(srv)
            time.sleep(2.0)

    def _video_session(self, conn, addr):
        try:
            # Cổng vừa bị đóng (ngoài khung giờ) trong lúc kết nối còn nằm
            # trong listen backlog: ESP32 có thể đã connect trong lúc cổng mở
            # rồi bị đóng ngay sau đó -> accept() nhận được kết nối "mồ côi"
            # nếu cổng mở lại. Từ chối ngay khi cổng đang đóng.
            if not self._conn_event.is_set():
                _close_sock(conn)
                return

            # Tối ưu socket nhận cho WiFi yếu:
            #  - TCP_NODELAY: ESP32 đẩy frame ngay, không chờ gom gói.
            #  - SO_KEEPALIVE: phát hiện peer chết.
            #  - SO_RCVBUF lớn: đủ chỗ đệm 1 frame JPEG vài trăm KB khi link chậm.
            try:
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
                conn.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 512 * 1024)
            except OSError:
                pass

            # Nếu ESP32 mất điện giữa khung hình, recv sẽ treo vô hạn nếu không
            # có timeout -> đặt timeout để tự ngắt và chờ kết nối lại.
            conn.settimeout(VIDEO_STALL_TIMEOUT)

            # Bắt tay: gửi mật khẩu, chờ AUTH_OK
            conn.sendall((AUTH_PASSWORD + "\n").encode())
            auth = b""
            while b"\n" not in auth:
                chunk = conn.recv(64)
                if not chunk:
                    return
                auth += chunk
                if len(auth) > 64:
                    break

            if b"AUTH_OK" not in auth:
                self._status(f"Authentication failed: {auth!r}")
                return

            with self.video_conn_lock:
                old_conn = self.video_conn
                self.video_conn = conn
                self.video_connected = True
                # Xoá frame của phiên cũ ngay khi giành quyền sở hữu queue.
                # Làm trong cùng lock với việc đổi video_conn để frame cuối
                # của phiên cũ không thể lọt vào queue sau khi đã xoá.
                self._clear_frames()
            # Chỉ giữ một phiên video: ESP32 mở kết nối mới trước khi kết nối cũ
            # kịp đóng -> đóng socket cũ để thread cũ thoát và không ghi đè
            # trạng thái của phiên mới.
            if old_conn is not None and old_conn is not conn:
                _close_sock(old_conn)
            self.esp_ip = addr[0]      # lưu IP ESP32 để hiển thị/dùng lại
            self._status(f"Video connected from ESP32 {addr[0]} (saved)")

            # Byte nằm sau '\n' (đầu frame kế tiếp) phải được giữ lại, không
            # được vứt — xem _StreamReader.
            nl = auth.find(b"\n")
            reader = _StreamReader(conn, auth[nl + 1:] if nl >= 0 else b"")

            bad_frames = 0
            last_seq = None
            while True:
                header = reader.read(4)
                if header is None:
                    break
                size = struct.unpack("<I", header)[0]
                if size == 0 or size > MAX_FRAME_SIZE:
                    self._status(f"Invalid frame size ({size}); disconnecting")
                    break
                payload = reader.read(size)
                if payload is None:
                    break

                # Định dạng mới: [len][seq][JPEG] với seq > 0. Nhận diện bằng
                # byte đầu payload là SOI JPEG (0xFFD8) — firmware cũ gửi
                # payload bắt đầu ngay bằng SOI, còn firmware mới gửi 4 byte
                # seq (số nguyên <= vài trăm nghìn nên byte đầu không phải 0xFF).
                seq = None
                if len(payload) > 4 and payload[:2] != JPEG_SOI:
                    seq = struct.unpack("<I", payload[:4])[0]
                    jpeg = payload[4:]
                else:
                    jpeg = payload

                # Chỉ nhận frame JPEG hợp lệ. Một frame thiếu SOI/EOI (driver
                # cắt cụt khi link chậm / cảm biến lỗi) nếu đưa vào OpenCV sẽ
                # decode ra ảnh rác (dải xanh/tím, bóng mờ) hoặc None. Bỏ ngay
                # tại đây để UI không bao giờ hiển thị ảnh hỏng và MP4 không
                # chứa frame rác.
                if (len(jpeg) < 4
                        or jpeg[:2] != JPEG_SOI
                        or jpeg[-2:] != JPEG_EOI):
                    bad_frames += 1
                    if bad_frames == 1 or bad_frames % 50 == 0:
                        self._status(f"Dropped corrupt JPEG frame "
                                     f"({bad_frames} total, {len(jpeg)} B)")
                    continue
                if seq is not None:
                    if last_seq is not None and seq <= last_seq:
                        # Frame trùng/cũ (thứ tự không tăng) -> bỏ, tránh
                        # ghi lặp/nhảy lùi trong file MP4 khi reconnect.
                        last_seq = seq
                        continue
                    last_seq = seq

                # Chỉ phiên hiện tại được đẩy frame vào queue dùng chung. Nếu
                # phiên này đã bị phiên mới thay thế trong lúc đọc/kiểm tra
                # JPEG thì dừng, tránh trộn frame cũ (kích thước/cấu hình khác)
                # vào phiên mới hoặc ghi nhầm vào file MP4.
                with self.video_conn_lock:
                    if self.video_conn is not conn:
                        break
                    try:
                        self.frames.put_nowait(jpeg)
                    except queue.Full:
                        # Bỏ frame cũ nhất rồi thử lại; vẫn đầy thì bỏ frame mới
                        try:
                            self.frames.get_nowait()
                            self.frames.put_nowait(jpeg)
                        except (queue.Empty, queue.Full):
                            pass
        except socket.timeout:
            self._status(f"No video data for {VIDEO_STALL_TIMEOUT:.0f} s — "
                         f"disconnecting so ESP32 can reconnect")
        except OSError as exc:
            # Socket đã bị đóng có chủ đích bởi thread khác (ngoài giờ /
            # ctrl_abort / phiên mới thay thế) không phải lỗi -> bóp báo.
            if self._conn_event.is_set() and getattr(exc, "winerror", None) != 10038:
                self._status(f"Video session error: {exc}")
        except Exception as exc:        # lỗi lạ không được làm chết tiến trình
            self._status(f"Unknown video session error: {exc}")
        finally:
            with self.video_conn_lock:
                is_current = (self.video_conn is conn)
                if is_current:
                    self.video_conn = None
                    self.video_connected = False
            _close_sock(conn)
            # Không xoá queue ở đây nữa: frame đã nhận trọn vẹn (JPEG hợp lệ)
            # vẫn còn trong queue sẽ được _pump xử lý — nếu đang ghi MP4 thì
            # vẫn được ghi (không mất dữ liệu cuối trước khi mất kết nối), còn
            # lúc chỉ xem thì _pump tự bỏ (không hiện "ảnh ma"). Phiên cũ kết
            # thúc sau khi phiên mới đã thay thế không được đụng trạng thái.
            if is_current:
                self._status("Video disconnected; waiting for ESP32 to reconnect...")

    # -- 3. TCP control --
    def _ctrl_server(self):
        while True:
            # Chờ cổng kết nối được mở (trong khung giờ lịch, hoặc lịch tắt).
            if not self._conn_event.wait(timeout=1.0):
                continue
            srv = None
            try:
                srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                srv.bind((SERVER_IP, CONTROL_PORT))
                srv.listen(1)
                srv.settimeout(1.0)      # chờ kết nối, định kỳ đánh giá lại cổng kết nối
            except OSError as exc:
                self._status(f"Cannot open control port {CONTROL_PORT}: {exc} "
                             f"(is another program using it?) — retrying in 5 s")
                _close_sock(srv)
                time.sleep(5.0)
                continue

            while self._conn_event.is_set():
                try:
                    conn, addr = srv.accept()
                except socket.timeout:
                    continue             # hết thời gian chờ -> kiểm tra lại cổng kết nối
                except OSError as exc:
                    self._status(f"Control connection accept error: {exc}")
                    break
                threading.Thread(target=self._ctrl_session, args=(conn, addr),
                                 daemon=True).start()

            _close_sock(srv)
            time.sleep(2.0)

    def _ctrl_session(self, conn, addr):
        # Cổng đã bị đóng (ngoài khung giờ) trong lúc kết nối nằm trong listen
        # backlog -> từ chối ngay, không nhận làm phiên control.
        if not self._conn_event.is_set():
            _close_sock(conn)
            return
        with self.ctrl_lock:
            old = self.ctrl_sock
            self.ctrl_sock = conn
            self.ctrl_connected = True
        # Chỉ giữ một phiên control. Nếu ESP32 mở kết nối mới trước khi phiên
        # cũ kịp đóng, đóng socket cũ để thread cũ thoát và không ghi đè trạng
        # thái của phiên mới.
        if old is not None and old is not conn:
            _close_sock(old)
        self.last_ctrl_rx = time.time()
        self.need_sync = True     # ESP32 vừa (kết nối lại) -> đồng bộ toàn bộ tham số
        self._status(f"Control channel connected from {addr[0]}:{CONTROL_PORT}")

        # Không đặt timeout cứng: kênh này im lặng khi không ai chỉnh gì. Việc
        # phát hiện "đã chết" do watchdog PING ở vòng UI đảm nhiệm.
        conn.settimeout(None)
        buf = b""
        try:
            while True:
                chunk = conn.recv(256)
                if not chunk:
                    break
                self.last_ctrl_rx = time.time()
                buf += chunk
                if len(buf) > 4096:          # dòng rác quá dài -> bỏ
                    buf = b""
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode("utf-8", errors="ignore").strip()
                    if text:
                        if self.on_ctrl_line:
                            try:
                                self.on_ctrl_line(text)
                            except Exception:
                                pass
        except OSError as exc:
            # Socket đã bị đóng có chủ đích bởi thread khác (allow_connections
            # (False) / ctrl_abort / phiên mới thay thế) không phải lỗi.
            if self._conn_event.is_set() and getattr(exc, "winerror", None) != 10038:
                self._status(f"Control channel error: {exc}")
        finally:
            closed_current = False
            with self.ctrl_lock:
                if self.ctrl_sock is conn:
                    self.ctrl_sock = None
                    self.ctrl_connected = False
                    closed_current = True
            _close_sock(conn)
            # Phiên cũ kết thúc sau khi phiên mới đã thay thế: không báo
            # "closed" và không đụng vào trạng thái của phiên mới.
            if closed_current:
                self._status("Control channel closed")

    # -- API cho UI --
    @staticmethod
    def _clamp_params(params):
        """Kẹp mọi tham số vào miền hợp lệ trước khi gửi (chống lỗi UI)."""
        safe = {}
        for key, value in params.items():
            limits = SEND_LIMITS.get(key)
            if limits is None:
                continue
            try:
                ivalue = int(value)
            except (TypeError, ValueError):
                continue
            safe[key] = max(limits[0], min(limits[1], ivalue))
        return safe

    def send_params(self, params):
        safe = self._clamp_params(params)
        if not safe:
            return False
        line = "CFG " + " ".join(f"{k}={v}" for k, v in safe.items()) + "\n"
        if len(line) > CTRL_LINE_MAX:
            self._status("Configuration is too long; not sent (internal error)")
            return False

        with self.ctrl_lock:
            if self.ctrl_sock is None:
                return False
            try:
                self.ctrl_sock.sendall(line.encode())
                self.last_ctrl_tx = time.time()
                _console_log(f"TX> {line.strip()}")
                return True
            except OSError as exc:
                self._status(f"Command send failed: {exc}")
                return False

    def send_raw(self, text):
        with self.ctrl_lock:
            if self.ctrl_sock is None:
                return False
            try:
                self.ctrl_sock.sendall((text.strip() + "\n").encode())
                self.last_ctrl_tx = time.time()
                _console_log(f"TX> {text.strip()}")
                return True
            except OSError as exc:
                self._status(f"Command send failed: {exc}")
                return False

    def ctrl_watchdog(self):
        """Gửi PING khi kênh im lặng; cắt kênh nếu mất phản hồi quá lâu.
        Gọi từ main thread (vòng _pump).

        Quan trọng: chỉ thời điểm NHẬN (last_ctrl_rx) mới tính là "kênh sống";
        send_raw()/send_params() không được cập nhật last_ctrl_rx (trước đây chúng
        reset last_ctrl_rx -> PING 5 s/lần trông như kênh luôn sống nên kênh
        chết không bao giờ được cắt để ESP32 mở lại). """
        if not self.ctrl_connected:
            return
        now = time.time()
        idle = self.ctrl_idle_seconds()
        if idle >= CTRL_DEAD_AFTER:
            self._status("Control channel is unresponsive — closing it so ESP32 can reconnect")
            self.ctrl_abort()
            return
        last_tx = max(self.last_ctrl_tx, self._ping_sent)
        if now - last_tx >= CTRL_IDLE_PING:
            self._ping_sent = now
            self.send_raw("PING")


# --------------------------------------------------------------------------
# Giao diện Tkinter
# --------------------------------------------------------------------------
class ControlPanel:
    def __init__(self, root, link):
        self.root = root
        self.link = link
        self.vars = {}
        self.combos = {}
        self.checks = {}
        self.scales = {}
        self.value_labels = {}
        self.status_queue = queue.Queue()
        self.log_queue = queue.Queue()
        self.last_frame = None
        self.last_frame_size = None    # (w, h) từ JPEG gần nhất, kể cả khi không decode
        self.last_stat_res = None      # "240x240" từ dòng STAT gần nhất
        self._temporal_state = {}      # temporal IIR cho khử nhiễu hiển thị
        self.filter_mode = DEFAULT_FILTER_MODE
        self.view_rotate = DEFAULT_VIEW_ROTATE
        self._applying_preset = False   # preset đang ghi giá trị, không phải user
        self.frame_count = 0
        self.fps_measured = 0.0
        self._fps_t0 = time.time()
        self._send_job = None
        self._save_job = None
        self._last_send = 0.0     # time.monotonic() của lần gửi CFG gần nhất
        self._params_dirty = False  # UI đã đổi nhưng chưa nhấn Send
        self._building = True     # đang dựng UI: chưa gửi gì
        self._closing = False
        self._video_window_open = False
        self._new_frame = False   # có frame mới kể từ lần imshow trước

        # trạng thái ghi video
        self.record_writer = None
        self.record_size = None       # (w, h) của file đang ghi
        self.record_fps = 0.0
        self.record_path = ""
        self.record_frames = 0
        self.record_t0 = 0.0
        self._size_warned = False
        self.record_part = 1          # số thứ tự đoạn trong 1 lần bấm ghi
        self.record_seg_frames = 0    # frame đã ghi vào đoạn hiện tại
        self.record_seg_limit = 0     # số frame tối đa mỗi đoạn
        self.record_base = ""         # tên gốc dùng chung cho mọi đoạn
        self.record_tag = ""          # nhãn đoạn khi cửa sổ vượt midnight (vd. 23-24)
        self.record_half = ""         # 'first'/'second' của nửa đêm đang ghi
        self.record_window_id = None  # cửa sổ lịch đang ghi (để tách file khi đổi cửa sổ)
        self._manual_stop = False     # người dùng dừng thủ công, không tự start lại
        self._sched_last = 0.0        # thời điểm kiểm tra lịch gần nhất (1 giây/lần)
        self._sched_inside_prev = None  # trạng thái trong cửa sổ lần kiểm tra trước
        self.schedule_windows = []    # danh sách (start_str, end_str)

        self.status_var = tk.StringVar(value="Starting...")

        self._build_ui()
        # Nạp lại thông số đã lưu (nếu có); vẫn đang _building nên không gửi.
        if not self._load_settings():
            self._save_settings()   # file cũ (version < 2)/hỏng -> ghi lại mặc định mới
        self._waiting_frame = np.zeros((360, 640, 3), dtype=np.uint8)
        self._building = False    # từ đây mọi thay đổi mới được gửi đi
        self.link.status_cb = self._set_status_async
        self.link.on_ctrl_line = self.log_queue.put
        self.link.start()
        self.root.after(30, self._pump)

    # ---------- dựng giao diện ----------
    def _build_ui(self):
        self.root.title("ESP32-S3-CAM — OV2640 Control Panel")
        self.root.geometry("1180x760")

        main = ttk.Frame(self.root, padding=8)
        main.pack(fill="both", expand=True)

        # ---- bên trái: thông tin video ----
        left = ttk.Frame(main)
        left.pack(side="left", fill="both", expand=True)

        box = ttk.LabelFrame(left, text="Video (OpenCV window)", padding=8)
        box.pack(fill="both", expand=True)
        self.info = tk.Text(box, height=12, width=44, state="disabled",
                            font=("Consolas", 9))
        self.info.pack(fill="both", expand=True)

        # ---- bên phải: bảng điều khiển (rộng hơn để chia 2 cột) ----
        right = ttk.Frame(main, width=700)
        right.pack(side="right", fill="y", padx=(10, 0))
        right.pack_propagate(False)

        ttk.Label(right, text="Status:").pack(anchor="w", pady=(0, 2))
        ttk.Label(right, textvariable=self.status_var, wraplength=660,
                  foreground="#0a5").pack(anchor="w", pady=(0, 6))
        ttk.Separator(right).pack(fill="x", pady=(0, 6))

        notebook = ttk.Notebook(right)
        notebook.pack(fill="both", expand=True)

        self._build_image_tab(notebook)
        self._build_sensor_tab(notebook)

        # ---- hàng nút ----
        buttons = ttk.Frame(right)
        buttons.pack(fill="x", pady=(8, 2))

        # Cấu hình chỉ xuống ESP32 khi nhấn Send hoặc khi kênh control vừa
        # kết nối/lại kết nối — kéo slider không tự phát CFG (tiết kiệm
        # băng thông, tránh re-init camera liên tục).
        ttk.Button(buttons, text="Show video",
                   command=self._open_video_window).pack(side="left")
        self.send_button = ttk.Button(buttons, text="Send", command=self.apply)
        self.send_button.pack(side="left")
        ttk.Button(buttons, text="Defaults", command=self.reset_defaults).pack(side="left", padx=4)
        ttk.Button(buttons, text="Read status", command=self.read_stats).pack(side="left", padx=4)
        self.record_btn = ttk.Button(buttons, text="● Record MP4",
                                     command=self.toggle_record)
        self.record_btn.pack(side="left", padx=(4, 0))

        ttk.Button(right, text="Restart ESP32",
                   command=self.restart_esp).pack(fill="x", pady=(2, 4))

    def _scrollable_tab(self, notebook, title):
        """Tab có thanh cuộn dọc (Sensor có nhiều tham số, không đủ chiều cao)."""
        outer = ttk.Frame(notebook)
        notebook.add(outer, text=title)

        bg = ttk.Style().lookup("TFrame", "background", default="#f0f0f0")
        canvas = tk.Canvas(outer, borderwidth=0, highlightthickness=0,
                           background=bg)
        vsb = ttk.Scrollbar(outer, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=vsb.set)
        vsb.pack(side="right", fill="y")
        canvas.pack(side="left", fill="both", expand=True)

        body = ttk.Frame(canvas, padding=8)
        win = canvas.create_window((0, 0), window=body, anchor="nw")
        body.bind("<Configure>",
                  lambda _e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>",
                    lambda e: canvas.itemconfigure(win, width=e.width))

        def on_wheel(event):
            canvas.yview_scroll(int(-event.delta / 120), "units")

        body.bind("<Enter>", lambda _e: canvas.bind_all("<MouseWheel>", on_wheel))
        body.bind("<Leave>", lambda _e: canvas.unbind_all("<MouseWheel>"))
        return body

    def _build_image_tab(self, notebook):
        tab = ttk.Frame(notebook, padding=8)
        notebook.add(tab, text="Image")

        # Client-side display filter.
        row = ttk.Frame(tab)
        row.pack(fill="x", pady=2)
        ttk.Label(row, text="Display filter (PC)", width=27).pack(side="left")
        self.filter_combo = ttk.Combobox(row, state="readonly", width=20,
                                         values=FILTER_MODES)
        self.filter_combo.set(self.filter_mode)
        self.filter_combo.pack(side="left")
        self.filter_combo.bind("<<ComboboxSelected>>", self._on_filter_selected)

        # Xoay hiển thị: cảm biến gắn dọc nên PC xoay ảnh cho đúng chiều.
        row = ttk.Frame(tab)
        row.pack(fill="x", pady=2)
        ttk.Label(row, text="View rotation (PC)", width=27).pack(side="left")
        self.view_rotate_combo = ttk.Combobox(
            row, state="readonly", width=20,
            values=[name for name, _deg in VIEW_ROTATIONS])
        _rot_vals = [deg for _name, deg in VIEW_ROTATIONS]
        try:
            self.view_rotate_combo.current(_rot_vals.index(self.view_rotate))
        except ValueError:
            self.view_rotate_combo.current(0)
        self.view_rotate_combo.pack(side="left")
        self.view_rotate_combo.bind("<<ComboboxSelected>>",
                                    self._on_view_rotate_selected)

        # ---- Xử lý ảnh phía PC: chỉ ảnh hiển thị, KHÔNG gửi xuống ESP32 ----
        pcbox = ttk.LabelFrame(tab, padding=6,
                               text="PC image processing (display only, not sent to ESP32)")
        pcbox.pack(fill="x", pady=(8, 0))

        self.pc_vars = {}
        self.pc_scales = {}
        self.pc_value_labels = {}
        for name, label, lo, hi, default in PC_SLIDERS:
            row = ttk.Frame(pcbox)
            row.pack(fill="x", pady=1)
            ttk.Label(row, text=label, width=24).pack(side="left")
            var = tk.IntVar(value=default)
            self.pc_vars[name] = var
            value_lbl = ttk.Label(row, text=str(default), width=5, anchor="e")
            value_lbl.pack(side="right")
            self.pc_value_labels[name] = value_lbl

            def on_move(val, v=var, lbl=value_lbl):
                v.set(int(round(float(val))))
                lbl.config(text=str(v.get()))
                self._on_pc_manual_change()
            scale = ttk.Scale(row, from_=lo, to=hi, orient="horizontal",
                              command=on_move)
            scale.set(default)
            scale.pack(side="left", fill="x", expand=True, padx=4)
            self.pc_scales[name] = scale

        self.pc_clahe_var = tk.IntVar(value=PC_CLAHE_DEFAULT)
        ttk.Checkbutton(pcbox, text="Local contrast boost (CLAHE — may amplify noise)",
                        variable=self.pc_clahe_var,
                        command=self._on_pc_manual_change).pack(
                            anchor="w", pady=(2, 0))

        # ---- Cửa sổ ghi theo giờ trong ngày (local time của PC) ----
        wbox = ttk.LabelFrame(tab, padding=6, text="Recording windows (daily)")
        wbox.pack(fill="x", pady=(8, 0))

        self.schedule_enabled_var = tk.IntVar(value=0)
        self.schedule_windows = []      # list of (start_str, end_str)

        row = ttk.Frame(wbox)
        row.pack(fill="x", pady=1)
        ttk.Checkbutton(row, text="Record only during time windows",
                        variable=self.schedule_enabled_var,
                        command=self._on_schedule_toggle).pack(side="left")
        ttk.Label(row, text="Start").pack(side="left", padx=(12, 2))
        self.schedule_new_start_var = tk.StringVar(value="00:00")
        self.schedule_new_start_entry = ttk.Entry(row, textvariable=self.schedule_new_start_var,
                                                  width=6, justify="center")
        self.schedule_new_start_entry.pack(side="left")
        ttk.Label(row, text="–").pack(side="left", padx=2)
        ttk.Label(row, text="End").pack(side="left", padx=(6, 2))
        self.schedule_new_end_var = tk.StringVar(value="23:59")
        self.schedule_new_end_entry = ttk.Entry(row, textvariable=self.schedule_new_end_var,
                                                width=6, justify="center")
        self.schedule_new_end_entry.pack(side="left")
        ttk.Button(row, text="Add", width=6, command=self._on_schedule_add).pack(
            side="left", padx=(6, 0))

        vcmd = (self.root.register(self._validate_hm_text), "%P")
        for entry in (self.schedule_new_start_entry, self.schedule_new_end_entry):
            entry.configure(validate="key", validatecommand=vcmd)
            entry.bind("<Return>", lambda _e: self._on_schedule_add())

        row = ttk.Frame(wbox)
        row.pack(fill="x", pady=1)
        self.schedule_listbox = tk.Listbox(wbox, height=4, exportselection=False)
        self.schedule_listbox.pack(fill="x", pady=(2, 0))
        btnrow = ttk.Frame(wbox)
        btnrow.pack(fill="x", pady=1)
        ttk.Button(btnrow, text="Remove selected",
                   command=self._on_schedule_remove).pack(side="left")

        self.schedule_label = ttk.Label(wbox, wraplength=640, foreground="#333")
        self.schedule_label.pack(fill="x", pady=(4, 0))
        ttk.Label(wbox, foreground="#666", wraplength=640,
                  text=("Each window is HH:MM–HH:MM (24-hour). A window crossing "
                        "midnight (e.g. 23:00 → 03:00) is split at 00:00 into two "
                        "files: ..._23-24.mp4 and ..._0-3.mp4. With the checkbox "
                        "on, recording starts and stops automatically at every "
                        "window edge.")).pack(fill="x", pady=(2, 0))

    def _build_sensor_tab(self, notebook):
        tab = self._scrollable_tab(notebook, "Sensor")

        # Toàn bộ tham số cấu hình cảm biến (gửi xuống ESP32 qua CFG).
        for name, label, lo, hi, default in SLIDERS:
            row = ttk.Frame(tab)
            row.pack(fill="x", pady=1)
            ttk.Label(row, text=label, width=27).pack(side="left")
            var = tk.IntVar(value=default)
            self.vars[name] = var
            value_lbl = ttk.Label(row, text=str(default), width=5, anchor="e")
            value_lbl.pack(side="right")
            self.value_labels[name] = value_lbl

            def on_move(val, v=var, lbl=value_lbl):
                v.set(int(round(float(val))))
                lbl.config(text=str(v.get()))
                self._mark_dirty()

            scale = ttk.Scale(row, from_=lo, to=hi, orient="horizontal",
                              command=on_move)
            scale.set(default)
            scale.pack(side="left", fill="x", expand=True, padx=6)
            # Lưới an toàn: thả chuột / nhả phím cũng gửi ngay, kể cả khi nền
            # tảng không phát `command` cho lần thay đổi cuối.
            scale.bind("<ButtonRelease-1>", lambda _e: self._mark_dirty())
            scale.bind("<KeyRelease>", lambda _e: self._mark_dirty())
            self.scales[name] = scale

        # Standard resolution.
        row = ttk.Frame(tab)
        row.pack(fill="x", pady=(8, 2))
        ttk.Label(row, text="Resolution", width=27).pack(side="left")
        self.combos["framesize"] = ttk.Combobox(
            row, state="readonly", width=20,
            values=[f"{n}  (#{i})" for n, i in FRAME_SIZES])
        self.combos["framesize"].current(DEFAULTS["framesize"])
        self.combos["framesize"].pack(side="left")
        self.combos["framesize"].bind("<<ComboboxSelected>>",
                                      lambda _e: self._on_framesize_selected())

        # ---- Crop (PC, tọa độ tuyệt đối trên RAW): nhập số pixel mỗi cạnh ----
        row = ttk.Frame(tab)
        row.pack(fill="x", pady=(2, 0))
        ttk.Label(row, text="Crop raw (px)", width=27).pack(side="left")
        self.crop_vars = {}
        self.crop_entries = {}
        vcmd = (self.root.register(self._validate_crop_text), "%P")
        for name, label in CROP_SIDES:
            ttk.Label(row, text=label).pack(side="left", padx=(0, 2))
            var = tk.StringVar(value="0")
            self.crop_vars[name] = var
            entry = ttk.Entry(row, textvariable=var, width=5, justify="right",
                              validate="key", validatecommand=vcmd)
            entry.pack(side="left", padx=(0, 8))
            entry.bind("<Return>", lambda _e, n=name: self._on_crop_edited(n))
            entry.bind("<FocusOut>", lambda _e, n=name: self._on_crop_edited(n))
            self.crop_entries[name] = entry

        self.crop_enabled_var = tk.IntVar(value=1)

        hint_row = ttk.Frame(tab)
        hint_row.pack(fill="x", pady=(0, 2))
        self.crop_hint = ttk.Label(hint_row, foreground="#666")
        self.crop_hint.pack(side="left")
        ttk.Checkbutton(hint_row, text="Enable crop",
                        variable=self.crop_enabled_var,
                        command=self._on_crop_toggle).pack(side="right")

        self._init_crop_defaults()
        self._sync_crop_ui()
        self._sync_crop_state()

        ttk.Separator(tab).pack(fill="x", pady=4)

        # ---- nhóm tuỳ chọn: chia 2 cột để hạn chế phải cuộn ----
        opts = ttk.Frame(tab)
        opts.pack(fill="x")
        col_a = ttk.Frame(opts)
        col_a.pack(side="left", fill="x", expand=True)
        col_b = ttk.Frame(opts)
        col_b.pack(side="left", fill="x", expand=True)

        def add_check(parent, name, label):
            var = tk.IntVar(value=DEFAULTS[name])
            self.checks[name] = var
            ttk.Checkbutton(parent, text=label, variable=var,
                            command=self._mark_dirty).pack(anchor="w", pady=1)

        # Cột trái: flip / mirror và auto exposure / gain.
        add_check(col_a, "hmirror", "Horizontal mirror")
        add_check(col_a, "vflip", "Vertical flip")
        add_check(col_a, "aec", "Auto Exposure (AEC)")
        add_check(col_a, "agc", "Auto Gain (AGC)")
        add_check(col_a, "aec2", "Alternate AEC mode (aec2)")
        add_check(col_a, "clk2x", "Internal 2x clock (CLKRC bit7)")

        # Cột phải: hiệu chỉnh điểm ảnh.
        add_check(col_b, "bpc", "BPC — black pixel correction")
        add_check(col_b, "wpc", "WPC — white pixel correction")
        add_check(col_b, "lenc", "LENC — lens shading correction")
        add_check(col_b, "raw_gma", "Gamma RAW")
        add_check(col_b, "banding", "Banding filter (50/60 Hz; default off)")

        ttk.Separator(tab).pack(fill="x", pady=4)

        # White balance + effects, mỗi mục một nửa chiều rộng.
        combos = ttk.Frame(tab)
        combos.pack(fill="x")

        row = ttk.Frame(combos)
        row.pack(side="left", fill="x", expand=True)
        ttk.Label(row, text="White balance", width=14).pack(side="left")
        self.combos["wb_mode"] = ttk.Combobox(row, state="readonly", width=18,
                                              values=[f"{n}" for n, _ in WB_MODES])
        self.combos["wb_mode"].current(0)
        self.combos["wb_mode"].pack(side="left")
        self.combos["wb_mode"].bind("<<ComboboxSelected>>", lambda _e: self._mark_dirty())

        row = ttk.Frame(combos)
        row.pack(side="left", fill="x", expand=True)
        ttk.Label(row, text="Color effect", width=14).pack(side="left")
        self.combos["effect"] = ttk.Combobox(row, state="readonly", width=18,
                                             values=[f"{n}" for n, _ in EFFECTS])
        self.combos["effect"].current(0)
        self.combos["effect"].pack(side="left")
        self.combos["effect"].bind("<<ComboboxSelected>>", lambda _e: self._mark_dirty())

        row = ttk.Frame(tab)
        row.pack(fill="x", pady=(2, 0))
        ttk.Label(row, text="AWB algorithm", width=14).pack(side="left")
        self.combos["awb"] = ttk.Combobox(
            row, state="readonly", width=24,
            values=["Advanced (0)", "Simple (1) — neutral"])
        self.combos["awb"].current(DEFAULTS["awb"])
        self.combos["awb"].pack(side="left")
        self.combos["awb"].bind("<<ComboboxSelected>>", lambda _e: self._mark_dirty())

        # Gửi tự động: bất kỳ thay đổi nào của checkbox (kể cả do code đặt giá
        # trị, không chỉ khi bấm chuột) đều lên lịch gửi cấu hình.
        for var in self.checks.values():
            var.trace_add("write", lambda *_a: self._mark_dirty())

    # ---------- crop RAW trên cảm biến ----------
    def _resolution_dims(self):
        """(width, height) của resolution đang chọn trong combobox."""
        idx = self.combos["framesize"].current()
        if idx < 0:
            idx = DEFAULTS["framesize"]
        name = FRAME_SIZES[idx][0].split(" ")[0]
        w, h = name.split("x")
        return int(w), int(h)

    def _crop_limit(self, name):
        """Giá trị tọa độ lớn nhất cho 1 cạnh: width-1 (Left/Right) hoặc
        height-1 (Bottom/Top) của resolution hiện tại."""
        w, h = self._resolution_dims()
        full = w if name in ("crop_left", "crop_right") else h
        return max(0, full - 1)

    def _crop_int(self, name):
        """Đọc ô nhập crop; ô trống / sai định dạng coi như 0."""
        if getattr(self, "crop_vars", None) is None:
            return 0
        try:
            return int(self.crop_vars[name].get())
        except (ValueError, tk.TclError):
            return 0

    def _init_crop_defaults(self):
        """Mặc định dải giữa: Bottom=180, Top=420, Left=0, Right=w-1.

        Ví dụ HD 1280x720 -> Left 0, Right 1279, Bottom 180, Top 420 (cao 240);
        XGA 1024x768 -> 0/1023/180/420; VGA 640x480 -> 0/639/180/420.
        Resolution thấp (h <= 420, tức 480x320 trở xuống) fallback full khung
        (0/w-1/0/h-1).
        """
        w, h = self._resolution_dims()
        left, right, bottom, top = _default_crop_for_dims(w, h)
        self.crop_vars["crop_left"].set(str(left))
        self.crop_vars["crop_right"].set(str(right))
        self.crop_vars["crop_bottom"].set(str(bottom))
        self.crop_vars["crop_top"].set(str(top))

    def _enforce_crop_pair(self, a, b, edited=None):
        """Đảm bảo 0 <= a < b <= limit cho cặp (Left, Right) / (Bottom, Top).

        Quy tắc (theo yêu cầu):
        - Giá trị vượt max của resolution -> lấy max.
        - Người dùng nhập Left/Bottom >= Right/Top -> lấy Right/Top - 1.
        - Người dùng nhập Right/Top <= Left/Bottom -> lấy Left/Bottom + 1.
        edited = tên ô vừa nhập (a hoặc b) để chọn đúng vế cần sửa."""
        lim = self._crop_limit(a)
        va = min(max(0, self._crop_int(a)), lim)
        vb = min(max(0, self._crop_int(b)), lim)
        if lim <= 0:
            va = vb = 0
        elif edited == a:
            # Vừa sửa Left/Bottom: nếu >= Right/Top -> Right/Top - 1 (kẹp 0).
            if va >= vb:
                if vb > 0:
                    va = vb - 1
                else:
                    va = 0
                    vb = 1              # giữ Left < Right khi Right = 0
        elif edited == b:
            # Vừa sửa Right/Top: nếu <= Left/Bottom -> Left/Bottom + 1.
            if vb <= va:
                if va < lim:
                    vb = va + 1
                else:
                    vb = lim
                    va = lim - 1
        elif va >= vb:
            # Đồng bộ (đổi resolution, nạp file...): ưu tiên cạnh dưới.
            if va < lim:
                vb = va + 1
            elif vb > 0:
                va = vb - 1
            else:
                va, vb = lim - 1, lim
        self.crop_vars[a].set(str(va))
        self.crop_vars[b].set(str(vb))

    def _validate_crop_text(self, proposed):
        # Chỉ cho nhập số (hoặc xoá trắng để gõ lại).
        return proposed == "" or proposed.isdigit()

    def _crop_enabled(self):
        var = getattr(self, "crop_enabled_var", None)
        try:
            return bool(int(var.get())) if var is not None else True
        except (ValueError, tk.TclError):
            return True

    def _update_crop_hint(self):
        """Hiển thị vùng crop, kích thước ESP32 sẽ stream và mức phóng to PC."""
        if getattr(self, "crop_hint", None) is None:
            return      # ô nhập còn đang dựng
        w, h = self._resolution_dims()
        if not self._crop_enabled():
            left, right, bottom, top = _sanitize_crop(
                w, h,
                self._crop_int("crop_left"), self._crop_int("crop_right"),
                self._crop_int("crop_bottom"), self._crop_int("crop_top"))
            if (left, right, bottom, top) != (0, w - 1, 0, h - 1):
                # Có tọa độ crop đã lưu nhưng checkbox đang tắt -> nói rõ là
                # ESP32 sẽ nhận full frame, tránh tưởng crop đã được áp dụng.
                self.crop_hint.config(
                    text=f"Crop OFF → gửi full {w}×{h} (bỏ qua crop "
                         f"{left}..{right}, {bottom}..{top}; tick Enable crop)")
            else:
                self.crop_hint.config(text=f"Crop off → {w}×{h} (1.00×)")
            return
        left, right, bottom, top = _sanitize_crop(
            w, h,
            self._crop_int("crop_left"), self._crop_int("crop_right"),
            self._crop_int("crop_bottom"), self._crop_int("crop_top"))
        idx = self.combos["framesize"].current()
        if idx < 0:
            idx = DEFAULTS["framesize"]
        fs = FRAME_SIZES[idx][1]
        geom = sensor_crop_window(fs, left, right, bottom, top)
        out_w, out_h = geom["out_w"], geom["out_h"]
        # Hệ số contain sau khi xoay hiển thị (RAW -> khung landscape w×h).
        deg = int(getattr(self, "view_rotate", DEFAULT_VIEW_ROTATE)) % 360
        if deg in (90, 270):
            shown_w, shown_h = out_h, out_w
        else:
            shown_w, shown_h = out_w, out_h
        zoom = min(w / float(max(1, shown_w)), h / float(max(1, shown_h)))
        self.crop_hint.config(
            text=f"RAW X {left}..{right}, Y từ đáy {bottom}..{top} → "
                 f"ESP32 {out_w}×{out_h} ({zoom:.2f}×)")

    def _sync_crop_state(self):
        """Bật/tắt crop: khoá hoặc mở các ô nhập và cập nhật readout."""
        if getattr(self, "crop_entries", None) is None:
            return
        enabled = self._crop_enabled()
        for entry in self.crop_entries.values():
            try:
                entry.state(["!disabled"] if enabled else ["disabled"])
            except tk.TclError:
                pass
        self._update_crop_hint()

    def _on_crop_toggle(self):
        if self._crop_enabled():
            self._sync_crop_ui()       # mở lại: kẹp theo resolution hiện tại
        self._sync_crop_state()
        self._mark_dirty()

    def _on_crop_edited(self, name):
        """Kẹp giá trị vừa nhập theo max của resolution và theo cặp đối
        (Left<Right, Bottom<Top), rồi cập nhật readout + gửi."""
        if name in ("crop_left", "crop_right"):
            self._enforce_crop_pair("crop_left", "crop_right", name)
        elif name in ("crop_top", "crop_bottom"):
            self._enforce_crop_pair("crop_bottom", "crop_top", name)
        self._update_crop_hint()
        self._mark_dirty()

    def _sync_crop_ui(self):
        """Kẹp toàn bộ ô crop theo resolution hiện tại, đảm bảo Left<Right
        và Bottom<Top, rồi vẽ lại readout."""
        if getattr(self, "crop_vars", None) is None:
            return
        for name, _label in CROP_SIDES:
            value = min(max(0, self._crop_int(name)), self._crop_limit(name))
            self.crop_vars[name].set(str(value))
        self._enforce_crop_pair("crop_left", "crop_right")
        self._enforce_crop_pair("crop_bottom", "crop_top")
        self._update_crop_hint()

    def _on_framesize_selected(self):
        # Resolution đổi -> tọa độ crop tuyệt đối tính lại từ full khung mới.
        self._init_crop_defaults()
        self._sync_crop_ui()
        self._mark_dirty()

    # ---------- thu thập / gửi tham số ----------
    def _collect(self):
        params = {name: var.get() for name, var in self.vars.items()}
        fs = self.combos["framesize"].current()
        params["framesize"] = FRAME_SIZES[fs][1] if fs >= 0 else DEFAULTS["framesize"]
        params["wb_mode"] = self.combos["wb_mode"].current()
        params["effect"] = self.combos["effect"].current()
        params["awb"] = self.combos["awb"].current()
        for name, var in self.checks.items():
            params[name] = int(var.get())
        for name, _label in CROP_SIDES:
            params[name] = self._crop_int(name)
        return params

    # ---------- lưu / nạp thông số đã chỉnh ----------
    def _settings_snapshot(self):
        try:
            sensor = self._collect()
        except Exception:
            sensor = {}
        try:
            pc = self._pc_params()
        except tk.TclError:
            pc = dict(PC_DEFAULTS, pc_clahe=PC_CLAHE_DEFAULT)
        try:
            schedule = {
                "enabled": int(self.schedule_enabled_var.get()),
                "windows": [{"start": s, "end": e} for s, e in self.schedule_windows],
            }
        except (AttributeError, tk.TclError):
            schedule = {"enabled": 0, "windows": []}
        return {
            "version": SETTINGS_VERSION,
            "sensor": sensor,
            "pc": pc,
            "filter": self.filter_mode,
            "crop_enabled": int(self._crop_enabled()),
            "view_rotate": int(getattr(self, "view_rotate", DEFAULT_VIEW_ROTATE)),
            "schedule": schedule,
        }

    def _save_settings(self):
        job, self._save_job = self._save_job, None
        if job is not None:
            try:
                self.root.after_cancel(job)
            except tk.TclError:
                pass
        try:
            data = self._settings_snapshot()
            tmp = SETTINGS_FILE + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            os.replace(tmp, SETTINGS_FILE)
        except (OSError, ValueError) as exc:
            # Không làm sập UI chỉ vì không ghi được file cấu hình.
            try:
                self._log(f"Could not save settings: {exc}")
            except Exception:
                pass

    def _schedule_save(self):
        if self._building or self._closing:
            return
        if self._save_job is not None:
            try:
                self.root.after_cancel(self._save_job)
            except tk.TclError:
                pass
        try:
            self._save_job = self.root.after(SETTINGS_SAVE_DEBOUNCE_MS,
                                             self._save_settings)
        except tk.TclError:
            self._save_job = None

    def _load_settings(self):
        """Nạp lại thông số đã lưu. Gọi lúc khởi tạo, khi _building còn True."""
        try:
            with open(SETTINGS_FILE, "r", encoding="utf-8") as f:
                data = json.load(f)
        except (OSError, ValueError):
            return False
        data = _migrate_settings(data)
        if data is None:
            return False

        sensor = data.get("sensor")
        if isinstance(sensor, dict):
            safe = CameraLink._clamp_params(sensor)
            for name, var in self.vars.items():
                if name in safe:
                    var.set(safe[name])
                    self.scales[name].set(safe[name])
                    self.value_labels[name].config(text=str(safe[name]))
            for name, var in self.checks.items():
                if name in safe:
                    var.set(safe[name])
            if "framesize" in safe:
                for idx, (_, fs) in enumerate(FRAME_SIZES):
                    if fs == safe["framesize"]:
                        self.combos["framesize"].current(idx)
                        break
            if "wb_mode" in safe:
                self.combos["wb_mode"].current(safe["wb_mode"])
            if "effect" in safe:
                self.combos["effect"].current(safe["effect"])
            if "awb" in safe:
                self.combos["awb"].current(safe["awb"])
            for name, var in self.crop_vars.items():
                if name in safe:
                    var.set(str(safe[name]))
            # File cũ (hoặc chưa chỉnh) để crop cả 4 cạnh = 0 -> áp mặc định
            # mới: Left/Top = 0, Right/Bottom = giới hạn (tránh 0/0 vi phạm
            # Left < Right). Giá trị crop có thực (không toàn 0) thì giữ và
            # kẹp/enforce trong _sync_crop_ui.
            if all(self._crop_int(n) == 0 for n, _ in CROP_SIDES):
                self._init_crop_defaults()
            self._sync_crop_ui()

        enabled = data.get("crop_enabled")
        if enabled is not None:
            try:
                self.crop_enabled_var.set(1 if int(enabled) else 0)
            except (TypeError, ValueError):
                pass
        self._sync_crop_state()

        try:
            vr = int(data.get("view_rotate", DEFAULT_VIEW_ROTATE))
        except (TypeError, ValueError):
            vr = DEFAULT_VIEW_ROTATE
        valid_rot = [v for _n, v in VIEW_ROTATIONS]
        if vr not in valid_rot:
            vr = DEFAULT_VIEW_ROTATE
        self.view_rotate = vr
        try:
            self.view_rotate_combo.current(valid_rot.index(vr))
        except (tk.TclError, ValueError):
            pass

        pc = data.get("pc")
        if isinstance(pc, dict):
            pc_limits = {name: (lo, hi)
                         for name, _, lo, hi, _ in PC_SLIDERS}
            for name, var in self.pc_vars.items():
                lo, hi = pc_limits[name]
                try:
                    value = max(lo, min(hi, int(pc[name])))
                except (KeyError, TypeError, ValueError):
                    continue
                var.set(value)
                self.pc_scales[name].set(value)
                self.pc_value_labels[name].config(text=str(value))
            try:
                self.pc_clahe_var.set(
                    1 if int(pc.get("pc_clahe", PC_CLAHE_DEFAULT)) else 0)
            except (TypeError, ValueError):
                pass

        flt = data.get("filter")
        if flt in FILTER_MODES:
            self.filter_mode = flt
            self.filter_combo.set(flt)

        sched = data.get("schedule")
        if isinstance(sched, dict):
            try:
                self.schedule_enabled_var.set(1 if int(sched.get("enabled", 0)) else 0)
            except (TypeError, ValueError):
                pass
            self.schedule_windows = []
            windows = sched.get("windows")
            if isinstance(windows, list):
                for w in windows:
                    if isinstance(w, dict):
                        s = w.get("start")
                        e = w.get("end")
                        if (isinstance(s, str) and isinstance(e, str)
                                and parse_hm(s) is not None
                                and parse_hm(e) is not None):
                            self.schedule_windows.append((s, e))
        self._refresh_listbox()
        self._update_schedule_label()
        return True

    # ---------- lịch ghi theo giờ trong ngày ----------
    def _schedule_windows_minutes(self):
        """Danh sách (start, end) phút của các cửa sổ hợp lệ."""
        result = []
        for s, e in self.schedule_windows:
            start = parse_hm(s)
            end = parse_hm(e)
            if start is not None and end is not None:
                result.append((start, end))
        return result

    def _schedule_find_window(self, now=None):
        """Cửa sổ đầu tiên chứa thời điểm `now` (local). Trả (start, end) hoặc None."""
        times = self._schedule_windows_minutes()
        if not times:
            return None
        if now is None:
            now = time.time()
        lt = time.localtime(now)
        minutes = lt.tm_hour * 60 + lt.tm_min + lt.tm_sec / 60.0
        for start, end in times:
            if window_contains(start, end, minutes):
                return start, end
        return None

    def _schedule_inside(self, now=None):
        """True nếu giờ hiện tại nằm trong ít nhất một cửa sổ đã cấu hình."""
        if not self.schedule_enabled_var.get():
            return True
        return self._schedule_find_window(now) is not None

    def _schedule_tag(self):
        """Nhãn đoạn file của cửa sổ đang active (nếu vượt midnight), hoặc ''."""
        if not self.schedule_enabled_var.get():
            return ""
        found = self._schedule_find_window()
        if found is None:
            return ""
        now = time.time()
        lt = time.localtime(now)
        minutes = lt.tm_hour * 60 + lt.tm_min + lt.tm_sec / 60.0
        return window_tag(found[0], found[1], minutes)

    def _refresh_listbox(self):
        """Vẽ lại Listbox hiển thị danh sách cửa sổ."""
        if getattr(self, "schedule_listbox", None) is None:
            return
        try:
            self.schedule_listbox.delete(0, tk.END)
        except tk.TclError:
            return
        for s, e in self.schedule_windows:
            self.schedule_listbox.insert(tk.END, f"{s} – {e}")

    def _update_schedule_label(self, inside=None):
        """Cập nhật dòng trạng thái của ô lịch (~1 giây/lần)."""
        if getattr(self, "schedule_label", None) is None:
            return
        if not self.schedule_enabled_var.get():
            self.schedule_label.config(
                text="Scheduling off — record anytime with the Record button")
            self._refresh_listbox()
            return
        times = self._schedule_windows_minutes()
        if not times:
            self.schedule_label.config(
                text="No windows configured — recording is paused")
            self._refresh_listbox()
            return
        parts = []
        for start, end in times:
            if start == end:
                parts.append("00:00–24:00 (24h)")
            elif start < end:
                parts.append(f"{format_hm(start)}–{format_hm(end)}")
            else:
                parts.append(f"{format_hm(start)}–{format_hm(end)} (midnight)")
        self._refresh_listbox()
        if inside is None:
            inside = self._schedule_inside()
        if not inside:
            state = "outside all windows — waiting"
        elif self._manual_stop:
            state = "inside a window — manual stop (press Record to start)"
        elif self.record_writer is not None:
            state = "inside a window — recording"
        else:
            state = "inside a window — waiting to start"
        self.schedule_label.config(text=f"Windows: {'; '.join(parts)} — {state}")

    def _maybe_midnight_rotate(self):
        """Tách file ở 00:00 khi cửa sổ đang active vượt midnight và nửa đổi."""
        if self.record_writer is None:
            return
        found = self._schedule_find_window()
        if found is None:
            return
        start, end = found
        now = time.time()
        lt = time.localtime(now)
        minutes = lt.tm_hour * 60 + lt.tm_min + lt.tm_sec / 60.0
        if start <= end:
            return
        half = window_half(start, end, minutes)
        if not half or half == self.record_half:
            return
        if half == "second" and self.record_half == "first":
            if self._rotate_segment(tag=window_tag(start, end, minutes),
                                     reason="midnight"):
                self._log(f"Recording: midnight split -> "
                          f"{os.path.basename(self.record_path)}")

    def _maybe_window_change_rotate(self, inside, now):
        """Đang ghi trong khung giờ này, đến giờ của cửa sổ kế tiếp (cửa sổ
        liền kề, không còn khe hở ngoài lịch) -> chốt file cũ, mở file mới.
        """
        if self.record_writer is None:
            return False
        lt = time.localtime(now)
        minutes = lt.tm_hour * 60 + lt.tm_min + lt.tm_sec / 60.0
        found = None
        for start, end in self._schedule_windows_minutes():
            if window_contains(start, end, minutes):
                found = (start, end, window_half(start, end, minutes))
                break
        if found is None:
            return False
        start, end, half = found
        new_id = (start, end, half)
        if (self.record_window_id is not None
                and self.record_window_id != new_id):
            self.record_half = half
            self.record_window_id = new_id
            self._rotate_segment(tag=window_tag(start, end, minutes),
                                 reason="window changed", restart_base=True)
            return True
        return False

    def _tick_schedule(self):
        """Kiểm tra lịch ~1 giây/lần: mở/đóng kết nối ESP32, tự start/stop ghi
        và tách file ở nửa đêm / khi đổi cửa sổ."""
        now = time.time()
        if self._sched_last and now - self._sched_last < 1.0:
            return
        self._sched_last = now
        enabled = bool(self.schedule_enabled_var.get())
        if enabled:
            inside = self._schedule_inside(now)
        else:
            inside = True   # lịch tắt -> luôn cho phép kết nối
        # Mở/đóng kết nối ESP32 chỉ khi trạng thái thay đổi (tiết kiệm năng lượng
        # khi ngoài khung giờ: ESP32 không thể nối, ngừng gửi video).
        if inside != self._sched_inside_prev:
            self.link.allow_connections(inside)
            self._sched_inside_prev = inside
            if inside:
                self._set_status("Inside recording window — ESP32 connection allowed")
            else:
                self._set_status("Outside recording window — ESP32 connection closed")
        if not enabled:
            return
        self._update_schedule_label(inside)
        if inside:
            if (self.record_writer is None and not self._manual_stop
                    and self.last_frame is not None):
                self._start_record("window opened")
                return
            if self.record_writer is not None:
                if not self._maybe_window_change_rotate(inside, now):
                    self._maybe_midnight_rotate()
        else:
            if self.record_writer is not None:
                self._stop_record("recording window closed")
            self._manual_stop = False
            self.record_window_id = None

    def _on_schedule_toggle(self):
        # Phản hồi ngay (mở/đóng cổng kết nối khi vừa tắt/bật lịch) thay vì
        # đợi nhịp _tick_schedule 1 giây.
        self._sched_last = 0.0
        self._tick_schedule()
        self._update_schedule_label()
        self._schedule_save()

    def _on_schedule_add(self):
        s = self.schedule_new_start_var.get().strip()
        e = self.schedule_new_end_var.get().strip()
        start = parse_hm(s)
        end = parse_hm(e)
        if start is None or end is None:
            self._set_status("Invalid time — use HH:MM (24-hour)")
            return
        # Không chấp nhận thời gian trùng lặp: cắt phần bị chồng ch với cửa sổ
        # đã lưu, chỉ giữ phần còn lại (ví dụ có 09:00-15:00 thì thêm 12:00-16:00
        # sẽ để lại 09:00-15:00 và 15:00-16:00).
        fragments = self._schedule_clip_window(s, e)
        if not fragments:
            self._set_status("Time window is already covered — nothing added")
            return
        for fs, fe in fragments:
            self.schedule_windows.append((fs, fe))
        self.schedule_new_start_var.set("00:00")
        self.schedule_new_end_var.set("23:59")
        self._refresh_listbox()
        self._update_schedule_label()
        self._schedule_save()

    def _on_schedule_remove(self):
        if getattr(self, "schedule_listbox", None) is None:
            return
        sel = self.schedule_listbox.curselection()
        if not sel:
            return
        idx = sel[0]
        if 0 <= idx < len(self.schedule_windows):
            del self.schedule_windows[idx]
            self._refresh_listbox()
            self._update_schedule_label()
            self._schedule_save()

    def _validate_hm_text(self, proposed):
        # Chỉ cho số và dấu hai chấm trong lúc gõ; kiểm tra thật khi nhấn Add.
        return proposed == "" or all(ch.isdigit() or ch == ":" for ch in proposed)

    def _schedule_covered_minutes(self):
        """Mảng 1440 booleans: phút nào trong ngày đang bị các cửa sổ đã lưu
        bao phủ (dùng để kiểm tra/chồng ghép cửa sổ mới)."""
        covered = [False] * 1440
        for s, e in self.schedule_windows:
            sm = parse_hm(s)
            em = parse_hm(e)
            if sm is None or em is None:
                continue
            if sm == em:                    # 00:00-00:00 coi như cả ngày
                for i in range(1440):
                    covered[i] = True
            elif sm < em:
                for i in range(sm, em):
                    covered[i] = True
            else:                           # vượt nửa đêm
                for i in range(sm, 1440):
                    covered[i] = True
                for i in range(0, em):
                    covered[i] = True
        return covered

    def _schedule_clip_window(self, s, e):
        """Cắt phần của cửa sổ [s, e) bị trùng với cửa sổ đã lưu, trả về danh
        sách các đoạn (s_str, e_str) còn lại không chồng ch overlapping."""
        sm = parse_hm(s)
        em = parse_hm(e)
        if sm is None or em is None or sm == em:
            return []
        covered = self._schedule_covered_minutes()
        if sm < em:
            minutes = list(range(sm, em))
        else:
            minutes = list(range(sm, 1440)) + list(range(0, em))
        fragments = []
        run_start = None
        prev = None
        for m in minutes:
            if not covered[m]:
                if run_start is None:
                    run_start = m
                prev = m
            else:
                if run_start is not None:
                    end_min = (prev + 1) % 1440
                    fragments.append((format_hm(run_start), format_hm(end_min)))
                    run_start = None
        if run_start is not None:
            end_min = (prev + 1) % 1440
            fragments.append((format_hm(run_start), format_hm(end_min)))
        return fragments

    def _apply_filter_preset(self, mode):
        """Ghi giá trị preset vào các thanh trượt PC (không cộng dồn)."""
        preset = FILTER_PRESETS.get(mode)
        if preset is None:              # "custom" hoặc tên lạ -> giữ nguyên
            return
        limits = {name: (lo, hi) for name, _, lo, hi, _ in PC_SLIDERS}
        self._applying_preset = True
        try:
            for name, value in preset.items():
                var = self.pc_vars.get(name)
                if var is None or name not in limits:
                    continue
                lo, hi = limits[name]
                value = max(lo, min(hi, int(value)))
                var.set(value)
                self.pc_scales[name].set(value)
                self.pc_value_labels[name].config(text=str(value))
            self.pc_clahe_var.set(1 if preset.get("pc_clahe") else 0)
        finally:
            self._applying_preset = False

    def _on_pc_manual_change(self):
        """Người dùng kéo thanh trượt / bật CLAHE -> preset không còn khớp."""
        if not self._applying_preset and not self._building:
            if self.filter_mode != "custom":
                self.filter_mode = "custom"
                try:
                    self.filter_combo.set("custom")
                except tk.TclError:
                    pass
        self._schedule_save()

    def _on_filter_selected(self, _event=None):
        self.filter_mode = self.filter_combo.get()
        self._apply_filter_preset(self.filter_mode)
        self._schedule_save()

    def _on_view_rotate_selected(self, _event=None):
        idx = self.view_rotate_combo.current()
        if 0 <= idx < len(VIEW_ROTATIONS):
            self.view_rotate = int(VIEW_ROTATIONS[idx][1])
        self._new_frame = True        # vẽ lại khung hình ngay
        self._schedule_save()

    def _mark_dirty(self):
        """Đánh dấu cấu hình đã đổi nhưng CHƯA gửi xuống ESP32: chỉ lưu
        settings và đổi nhãn nút Send thành "Send *". Việc phát CFG do nút
        Send (apply) hoặc đồng bộ khi kết nối lại (need_sync) đảm nhiệm."""
        if self._building or self._closing:
            return
        self._schedule_save()
        if not self._params_dirty:
            self._params_dirty = True
            try:
                self.send_button.config(text="Send *")
            except (AttributeError, tk.TclError):
                pass

    def apply(self):
        """Gửi cấu hình xuống ESP32.

        Hai lần gửi liên tiếp luôn cách nhau >= SEND_MIN_INTERVAL giây: nếu chưa
        đủ thời gian giãn cách thì hẹn lại, và mọi thay đổi trong lúc chờ được
        gộp vào đúng một lần gửi (lấy trạng thái cuối của UI).
        """
        # Huỷ lệnh gửi đang chờ (nếu có) để một lần đổi không gửi 2 lần.
        job, self._send_job = self._send_job, None
        if job is not None:
            try:
                self.root.after_cancel(job)
            except tk.TclError:
                pass
        if self._closing:
            return

        now = time.monotonic()
        wait = self._last_send + SEND_MIN_INTERVAL - now
        if wait > 0:
            try:
                self._send_job = self.root.after(int(wait * 1000) + 1, self.apply)
            except tk.TclError:
                self._send_job = None
            return

        try:
            params = self._collect()
        except Exception as exc:        # ô nhập rác không được làm sập UI
            self._set_status(f"Invalid value: {exc}")
            return
        crop_on = self._crop_enabled()
        if not crop_on:
            # Checkbox tắt: vẫn giữ giá trị trong UI/settings, nhưng gửi toàn
            # khung (Left=0, Right=w-1, Bottom=0, Top=h-1) xuống ESP32.
            w, h = self._resolution_dims()
            params["crop_left"] = 0
            params["crop_right"] = max(0, w - 1)
            params["crop_bottom"] = 0
            params["crop_top"] = max(0, h - 1)
        if not self.link.send_params(params):
            # Gửi hụt (control chưa nối / vừa đứt): KHÔNG chặn lần gửi kế tiếp
            # 1 s (chỉ tính giãn cách khi gửi thành công), và đánh dấu need_sync
            # để khi ESP32 nối lại kênh control sẽ nhận đủ trạng thái mới nhất.
            self.link.need_sync = True
            self._set_status("Control channel is not connected — parameters were not sent")
            return
        self._last_send = now
        self._params_dirty = False
        try:
            self.send_button.config(text="Send")
        except (AttributeError, tk.TclError):
            pass
        crop_note = "" if crop_on else " (crop OFF -> full frame)"
        self._set_status("Configuration sent" + crop_note + ": " +
                         " ".join(f"{k}={v}" for k, v in list(params.items())[:4]) +
                         f" ... crop={params['crop_left']},{params['crop_right']},"
                         f"{params['crop_top']},{params['crop_bottom']}")

    def reset_defaults(self):
        for name, _, _, _, default in SLIDERS:
            self.vars[name].set(default)
            self.scales[name].set(default)
            self.value_labels[name].config(text=str(default))
        self.combos["framesize"].current(DEFAULTS["framesize"])
        self.combos["wb_mode"].current(0)
        self.combos["effect"].current(0)
        self.combos["awb"].current(DEFAULTS["awb"])
        for name, var in self.checks.items():
            var.set(DEFAULTS[name])
        self.crop_enabled_var.set(1)
        self._init_crop_defaults()
        self._sync_crop_ui()
        self._sync_crop_state()
        self.filter_mode = DEFAULT_FILTER_MODE
        self.filter_combo.set(DEFAULT_FILTER_MODE)
        self.view_rotate = DEFAULT_VIEW_ROTATE
        try:
            self.view_rotate_combo.current(
                [deg for _n, deg in VIEW_ROTATIONS].index(DEFAULT_VIEW_ROTATE))
        except (tk.TclError, ValueError):
            pass
        for name, var in self.pc_vars.items():
            var.set(PC_DEFAULTS[name])
            self.pc_scales[name].set(PC_DEFAULTS[name])
            self.pc_value_labels[name].config(text=str(PC_DEFAULTS[name]))
        # Đặt lại preset sau khi ghi sliders; _apply_filter_preset cũng đặt
        # pc_clahe trong vùng _applying_preset nên không bị chuyển thành custom.
        self._apply_filter_preset(DEFAULT_FILTER_MODE)
        self.filter_mode = DEFAULT_FILTER_MODE
        self.filter_combo.set(DEFAULT_FILTER_MODE)
        # Không tự gửi: reset chỉ đánh dấu dirty, người dùng nhấn Send khi sẵn sàng.
        self._mark_dirty()

    def restart_esp(self):
        if not self.link.send_raw("RESTART"):
            self._set_status("Control channel is not connected")
            return
        self._set_status("ESP32 restart requested")

    def read_stats(self):
        if not self.link.send_raw("STAT"):
            self._set_status("Control channel is not connected")
            return
        self._set_status("Requested ESP32 status...")

    # ---------- ghi video MP4 ----------
    def toggle_record(self):
        """Bật/tắt ghi video ra thư mục RECORD_DIR.

        Khi lịch đang bật và ngoài cửa sổ, nút Record bị chặn (không ghi
        ngoài cửa sổ). Dừng thủ công được giữ đến khi cửa sổ đóng/mở lại
        hoặc người dùng bấm Record để bắt đầu.
        """
        if self.record_writer is not None:
            self._stop_record("stopped by user")
            self._manual_stop = True
            return
        if self.schedule_enabled_var.get() and not self._schedule_inside():
            self._set_status("Outside the recording window — start blocked")
            self._log("Record: outside the active window; start blocked")
            return
        self._start_record()

    def _start_record(self, reason=""):
        if self.last_frame is None:
            self._set_status("No frames received — cannot start recording")
            return
        self._manual_stop = False
        try:
            os.makedirs(RECORD_DIR, exist_ok=True)
        except OSError as exc:
            self._set_status(f"Cannot create folder {RECORD_DIR}: {exc}")
            self._log(f"Recording: cannot create folder {RECORD_DIR} ({exc})")
            return

        try:
            target = max(1, int(self.vars["fps"].get()))
        except (KeyError, tk.TclError, ValueError):
            target = 15
        # Dùng FPS đã đo (kể cả ~2-4 fps HD trên link yếu) để file MP4 phát
        # đúng tốc độ thực; chỉ fallback target khi chưa có số đo.
        self.record_fps = _choose_record_fps(self.fps_measured, target)
        self.record_frames = 0
        self.record_t0 = time.time()
        self._size_warned = False
        self.record_path = ""
        self.record_part = 1
        self.record_seg_frames = 0
        # Tên gốc chung cho mọi đoạn của lần ghi này (kèm mili giây cho khỏi trùng)
        self.record_base = time.strftime("esp32cam_%Y%m%d_%H%M%S") + \
            f"_{int(time.time() * 1000) % 1000:03d}"
        # Nhãn đoạn khi cửa sổ vượt midnight: '23-24' trước 00:00,
        # '0-3' sau 00:00. Không có cửa sổ/không vượt midnight -> "".
        self.record_tag = ""
        self.record_half = ""
        self.record_window_id = None
        if self.schedule_enabled_var.get():
            found = self._schedule_find_window()
            if found is not None:
                now = time.time()
                lt = time.localtime(now)
                minutes = lt.tm_hour * 60 + lt.tm_min + lt.tm_sec / 60.0
                self.record_tag = window_tag(found[0], found[1], minutes)
                self.record_half = window_half(found[0], found[1], minutes)
                self.record_window_id = (found[0], found[1], self.record_half)
        self.record_seg_limit = (
            max(1, int(round(self.record_fps * RECORD_SEGMENT_SECONDS)))
            if RECORD_SEGMENT_SECONDS > 0 else 0)

        h, w = self.last_frame.shape[:2]
        if not self._open_writer(w, h):
            return
        self.record_btn.config(text="■ Stop recording")
        if RECORD_SEGMENT_SECONDS >= 60:
            seg = f", split every {RECORD_SEGMENT_SECONDS // 60} min"
        elif RECORD_SEGMENT_SECONDS > 0:
            seg = f", split every {RECORD_SEGMENT_SECONDS} s"
        else:
            seg = ""
        prefix = f" ({reason})" if reason else ""
        self._set_status(f"Recording to {RECORD_DIR} ({self.record_fps} fps{seg}){prefix}")
        self._log(f"Recording: {self.record_path} ({w}x{h}, {self.record_fps} fps{seg}){prefix}")

    def _open_writer(self, w, h):
        """Mở file MP4 mới; trả về True nếu thành công."""
        name = self.record_base or time.strftime("esp32cam_%Y%m%d_%H%M%S")
        if getattr(self, "record_tag", ""):
            name += f"_{self.record_tag}"       # nửa đêm: 23-24 / 0-3
        if self.record_part > 1:
            name += f"_p{self.record_part}"      # đoạn 2, 3... khi chia 5 phút
        path = os.path.join(RECORD_DIR, name + ".mp4")
        # Không ghi đè file cũ (bắt đầu 2 lần trong cùng giây)
        n = 1
        while os.path.exists(path):
            n += 1
            path = os.path.join(RECORD_DIR, f"{name}_{n}.mp4")

        for fourcc in RECORD_CODECS:
            writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*fourcc),
                                     self.record_fps, (w, h))
            if writer.isOpened():
                self.record_writer = writer
                self.record_size = (w, h)
                self.record_path = path
                return True
            writer.release()

        self.record_writer = None
        self.record_size = None
        self._set_status("Cannot open MP4 file (missing codec?) — see log")
        self._log(f"Recording: OpenCV could not open {path} with codecs {RECORD_CODECS}")
        return False

    def _record_frame(self, frame):
        """Ghi 1 frame vào file đang mở.

        Kích thước frame thay đổi (đổi độ phân giải, ESP32 reboot rồi nối lại...)
        chỉ khiến frame đó được resize cho khớp cỡ file, KHÔNG tạo file mới. File
        mới chỉ được tạo khi đủ một đoạn (RECORD_SEGMENT_SECONDS).

        Chống hỏng MP4:
          - bỏ frame None / rỗng / sai kiểu (writer có thể ghi frame lỗi ra file
            hỏng), đảm bảo mảng liền mạch đúng kích thước trước khi write;
          - lỗi OpenCV khi write -> dừng ghi (release writer để moov atom được
            ghi hoàn chỉnh, file đã ghi vẫn đọc được).
        """
        if self.record_writer is None:
            return
        if frame is None or getattr(frame, "size", 0) <= 0 or frame.ndim != 3:
            return
        if frame.dtype != np.uint8:
            try:
                frame = frame.astype(np.uint8)
            except (TypeError, ValueError):
                return
        h, w = frame.shape[:2]
        if (w, h) != self.record_size:
            try:
                frame = cv2.resize(frame, self.record_size,
                                   interpolation=cv2.INTER_AREA)
            except cv2.error as exc:
                self._log(f"Recording: could not resize {w}x{h} frame ({exc})")
                return
            if not self._size_warned:
                self._size_warned = True
                self._log(f"Recording: {w}x{h} frame differs from file size "
                          f"{self.record_size[0]}x{self.record_size[1]} "
                          f"-> resized to fit (same file)")
        # OpenCV VideoWriter yêu cầu mảng liền mạch; một mảng cắt/strided sẽ
        # làm encoder ghi rác hoặc ném lỗi giữa file -> làm hỏng MP4.
        if not frame.flags["C_CONTIGUOUS"]:
            frame = np.ascontiguousarray(frame)
        try:
            self.record_writer.write(frame)
            self.record_frames += 1
            self.record_seg_frames += 1
        except cv2.error as exc:
            self._log(f"Recording error: {exc}")
            self._stop_record("disk write error")
            return

        # Đủ thời lượng 1 đoạn -> chốt file và mở đoạn mới (không mất toàn bộ
        # bản ghi nếu file về sau bị lỗi).
        if self.record_seg_limit > 0 and self.record_seg_frames >= self.record_seg_limit:
            self._rotate_segment()

    def _rotate_segment(self, tag=None, reason="segment", restart_base=False):
        """Chốt file hiện tại, mở file đoạn kế tiếp với cùng kích thước.

        tag là None -> tách theo RECORD_SEGMENT_SECONDS (tăng _p2, _p3...).
        tag có giá trị -> đổi nhãn cửa sổ (tách ở nửa đêm) và quay về đoạn 1.
        restart_base=True -> cấp tên gốc mới (dùng khi mở cửa sổ mới / đổi
        cửa sổ; nếu không, file mới dùng lại tên gốc cũ và có hậu tố _2).
        Trả về True nếu file cũ đã được chốt và file mới mở thành công.
        """
        size = self.record_size
        prev = os.path.basename(self.record_path)
        self._close_writer()
        if size is None:
            return False
        if restart_base:
            self.record_base = time.strftime("esp32cam_%Y%m%d_%H%M%S") + \
                f"_{int(time.time() * 1000) % 1000:03d}"
        if tag is not None:
            self.record_tag = tag
            self.record_part = 1
            self.record_seg_frames = 0
            if reason == "midnight":
                self.record_half = "second"
        else:
            self.record_part += 1
            self.record_seg_frames = 0
        if not self._open_writer(*size):
            self._stop_record("could not open next segment", delete_empty=False)
            return False
        if tag is not None:
            self._log(f"Recording: {reason} -> new file "
                      f"{os.path.basename(self.record_path)} (previous: {prev})")
        else:
            self._log(f"Recording: {RECORD_SEGMENT_SECONDS} s reached -> new segment "
                      f"{os.path.basename(self.record_path)} (previous: {prev})")
        return True

    def _close_writer(self):
        if self.record_writer is not None:
            try:
                self.record_writer.release()
            except cv2.error:
                pass
            self.record_writer = None

    def _stop_record(self, reason, delete_empty=True):
        self._close_writer()
        self.record_size = None
        dur = max(0.0, time.time() - self.record_t0) if self.record_t0 else 0.0
        self.record_t0 = 0.0
        try:
            self.record_btn.config(text="● Record MP4")
        except tk.TclError:
            pass
        if not self.record_path:
            return

        if delete_empty and self.record_frames == 0:
            # Không có frame nào -> xoá file rỗng, tránh để lại clip 0 giây
            try:
                os.remove(self.record_path)
            except OSError:
                pass
            self._log(f"Recording: no frames received ({reason}) -> removed empty file")
            self.record_path = ""
            return

        # Đoạn cuối có thể rỗng nếu vừa xoay segment xong đã dừng (xoay mở
        # file mới ngay khi đủ frame của đoạn trước). Xoá file rỗng đó để
        # không để lại clip 0 giây/hỏng trên đĩa.
        if delete_empty and self.record_seg_frames == 0 and self.record_part > 1:
            try:
                os.remove(self.record_path)
            except OSError:
                pass
            self._log(f"Recording: removed empty trailing segment "
                      f"{os.path.basename(self.record_path)}")
            self.record_path = ""
            self.record_part -= 1

        if not self.record_path:
            # Các đoạn trước đã được chốt khi xoay segment; chỉ báo tổng kết.
            self._set_status(f"Saved {self.record_part} segments "
                             f"({self.record_frames} frames, ~{dur:.0f} s) — {reason}")
            self._log(f"Recording: saved {self.record_part} segments "
                      f"({self.record_frames} frames, ~{dur:.0f} s, {reason})")
            return

        seg_txt = f", {self.record_part} segments" if self.record_part > 1 else ""
        self._set_status(f"Saved {self.record_path} ({self.record_frames} frames, "
                         f"~{dur:.0f} s{seg_txt}) — {reason}")
        self._log(f"Recording: saved {self.record_path} ({self.record_frames} frames, "
                  f"~{dur:.0f} s{seg_txt}, {reason})")
        self.record_path = ""

    # ---------- vòng cập nhật video ----------
    def _pc_params(self):
        """Đọc tham số xử lý ảnh PC (không gửi xuống ESP32)."""
        try:
            p = {name: var.get() for name, var in self.pc_vars.items()}
            p["pc_clahe"] = int(self.pc_clahe_var.get())
            return p
        except tk.TclError:
            return dict(PC_DEFAULTS, pc_clahe=PC_CLAHE_DEFAULT)

    def _display_image(self, frame):
        """Xoay + fit tỉ lệ frame đã crop trên cảm biến rồi mới lọc hiển thị."""
        if frame is None:
            return frame
        try:
            params = self._collect()
        except Exception:
            params = {}
        try:
            img = prepare_display_frame(frame, params, self.view_rotate)
        except Exception:
            img = frame
        try:
            return apply_pc_image(img, self._pc_params(),
                                  temporal=getattr(self, "_temporal_state", None))
        except Exception:
            return img

    def _set_status_async(self, text):
        # Được gọi từ thread mạng -> chỉ đẩy vào queue, main thread sẽ hiển thị
        self.status_queue.put(text)

    def _set_status(self, text):
        # Dùng trong main thread (nút bấm, callback Tk)
        if not self._closing:
            self.status_var.set(text)

    def _drain_status(self):
        last = None
        try:
            while True:
                last = self.status_queue.get_nowait()
        except queue.Empty:
            pass
        if last is not None and not self._closing:
            self.status_var.set(last)

    def _drain_ctrl_log(self):
        try:
            while True:
                line = self.log_queue.get_nowait()
                _console_log(f"RX< {line}")
                if line.startswith("STAT"):
                    # Giữ resolution gần nhất để log "Video WxH" không hiện 0x0
                    # khi cửa sổ video đang đóng (không decode frame).
                    for part in line.split()[1:]:
                        if part.startswith("res="):
                            self.last_stat_res = part[4:]
                            break
                if line in ("OK", "PONG"):
                    continue          # phản hồi bình thường của CFG/PING
                self._log("ESP32: " + self._format_ctrl_line(line))
        except queue.Empty:
            pass

    def _format_ctrl_line(self, text):
        """Đổi dòng 'STAT fps=.. exp=.. rssi=..' thành câu dễ đọc + gợi ý."""
        # ESP32 chủ động báo khi camera init OK / đang lỗi (không cần bấm
        # Read status). Hệ thống vẫn stream/UI vẫn sống — chỉ mất hình.
        if text.startswith("EVT cam="):
            if "ok" in text:
                if self.last_frame is None and self.last_frame_size is None:
                    return ("CAMERA OK — sensor ready; waiting for the first "
                            "video frame")
                return "CAMERA OK — image streaming resumed"
            return ("CAMERA ERROR/NOT INITIALIZED — ESP32 keeps retrying every "
                    "5 s; system stays online. Check the camera cable, "
                    "power and seating, then it recovers by itself")
        if not text.startswith("STAT"):
            return text

        kv = {}
        for part in text.split()[1:]:
            if "=" in part:
                key, val = part.split("=", 1)
                kv[key] = val

        def num(key, default=0.0):
            raw = str(kv.get(key, default))
            raw = "".join(ch for ch in raw if ch.isdigit() or ch in "+-.")
            try:
                return float(raw)
            except ValueError:
                return float(default)

        fps, exp, rssi = num("fps"), num("exp"), num("rssi")
        length, send, heap = num("len"), num("send"), num("heap")
        gain, maxexp = num("gain"), num("maxexp")
        txp = num("txp")

        notes = []
        if kv.get("cam") == "0":
            notes.append("CAMERA ERROR/NOT INITIALIZED — ESP32 retries every 5 s; "
                         "check the camera cable and restart")
        if txp and txp < 80:
            notes.append("TX power is limited below 20 dBm — check the 5V/2A supply "
                         "and PHY configuration")
        if maxexp and exp >= maxexp * 0.95:
            notes.append("AEC reached the exposure limit — lower FPS (if FPS sets "
                         "the limit), add light, or reduce resolution")
        # 1 dòng ≈ HTS/PCLK ≈ 2300/10 MHz ≈ 0,23 ms (khung 4:3 binned).
        # Trần 2352 dòng ≈ 0,54 s: exposure được phép dài hơn 1 frame.
        if exp >= 1500:
            notes.append("very low light: long exposure (~0.35–0.54 s/frame); "
                         "moving subjects may blur")
        elif exp >= 600:
            notes.append("low light: long exposure (~0.14–0.23 s/frame); "
                         "low FPS is expected")
        # Gain thô đọc từ GAIN register OV2640 (0..255); đo live: cảnh tối +
        # 16MHz gain 4-5 sạch, 24MHz khi exp chạm trần bị gain 13-18 (grain).
        if gain >= 24:
            notes.append("high sensor gain (grain) — add light, lower XCLK "
                         "MHz, or set night=1 (extra exposure lines)")
        elif gain >= 10:
            notes.append("elevated sensor gain — image may show grain")
            if kv.get("xclk", "8") not in ("8", ""):
                notes.append("XCLK > 16 MHz with low light -> tint (grain); "
                             "use xclk 8 MHz + 2x (16 MHz) or night=1")
        if rssi != 0 and rssi <= -75:
            notes.append("weak Wi-Fi signal; move closer to the router")
        if send >= 200:
            notes.append("slow frame transmission")
        if length >= 100000:
            notes.append("very large JPEG frames — increase 'JPEG quality' "
                         "(higher value) to reduce Wi-Fi load")

        # Toàn bộ cấu hình cảm biến được gửi xuống ESP32 và đọc lại trong STAT:
        # cảnh báo nếu hardware read-back khác giá trị PC gửi (đồng bộ lỗi).
        if hasattr(self, "_collect"):
            try:
                want = self._collect()
            except Exception:
                want = {}
            for key, label in (("aec", "AEC"), ("agc", "AGC"),
                               ("bpc", "BPC"), ("wpc", "WPC"),
                               ("lenc", "LENC"), ("raw_gma", "RAW gamma"),
                               ("awb", "AWB"), ("hmirror", "H mirror"),
                               ("vflip", "V flip")):
                if key in kv and key in want:
                    try:
                        got = int(num(key, -99))
                        exp_val = int(want[key])
                    except (TypeError, ValueError):
                        continue
                    if got != exp_val:
                        notes.append(f"{label} read-back={got} ≠ sent={exp_val}")

        tail = ("  → " + "; ".join(notes)) if notes else ""
        mode = "" if kv.get("stream", "1") == "1" else "  [waiting: no client → 1 fps]"
        res = f"  size={kv['res']}" if "res" in kv else ""
        rb = ""
        if "aec" in kv and "agc" in kv:
            rb = (f"  sensor[aec={kv.get('aec')} agc={kv.get('agc')} "
                  f"bpc={kv.get('bpc')} wpc={kv.get('wpc')} lenc={kv.get('lenc')} "
                  f"raw={kv.get('raw_gma')} awb={kv.get('awb')} sh={kv.get('sh')} "
                  f"hm={kv.get('hm')} vf={kv.get('vf')} pclk={kv.get('pclk', '?')} "
                  f"xclk={kv.get('xclk', '?')}x{kv.get('clk2x', '?')} "
                  f"crop={kv.get('crop', '?')}]")
        return (f"fps={fps:.1f}  exp={int(exp)}/{int(maxexp) if maxexp else '?'} lines  "
                f"gain={kv.get('gain', '?')}  "
                f"len={int(length)} B  send={int(send)} ms  "
                f"rssi={int(rssi)} dBm  txp={int(txp) // 4 if txp else '?'} dBm  "
                f"heap={int(heap)} B{res}{rb}{tail}{mode}")

    def _log(self, text):
        _console_log(text)
        self.info.config(state="normal")
        self.info.insert("end", text + "\n")
        if int(self.info.index("end-1c").split(".")[0]) > 200:
            self.info.delete("1.0", "50.0")
        self.info.see("end")
        self.info.config(state="disabled")

    def _pump(self):
        """Vòng cập nhật 10 ms. Toàn bộ thân hàm nằm trong try/except/finally:
        một lỗi bất ngờ (JPEG hỏng, cửa sổ video bị đóng, OpenCV lỗi driver)
        KHÔNG được làm mất lịch after() - nếu mất, video và UI đứng im."""
        if self._closing:
            return

        reschedule = True
        try:
            self._drain_status()
            self._drain_ctrl_log()

            # Mất video -> bỏ ảnh cũ; nếu không, cửa sổ vẫn giữ frame cuối
            # (có thể đã hỏng) và trông như "ảnh ma" trong lúc chờ nối lại.
            if not self.link.video_connected and self.last_frame is not None:
                self.last_frame = None
                self._new_frame = True
            if not self.link.video_connected:
                try:
                    self._temporal_state.clear()
                except Exception:
                    pass

            # Tự bắt đầu/dừng theo cửa sổ giờ (~1 giây/lần bên trong _tick_schedule).
            self._tick_schedule()

            # Kênh điều khiển im lặng quá lâu -> PING, hoặc cắt để ESP32 nối lại
            try:
                self.link.ctrl_watchdog()
            except Exception:
                pass

            # ESP32 vừa kết nối lại kênh điều khiển -> đẩy lại toàn bộ cấu hình
            if self.link.ctrl_connected and self.link.need_sync:
                self.link.need_sync = False
                self.apply()

            # Chỉ decode JPEG khi có nơi dùng frame: đang ghi MP4, cửa sổ
            # video đang mở, hoặc lịch đang trong khung giờ (cần 1 frame mới
            # nhất để tự bắt đầu ghi khi cửa sổ mở). Không ai xem -> chỉ đếm
            # frame cho FPS, tiết kiệm ~5-15 ms CPU mỗi frame trên máy yếu.
            sched_wants_frame = (self.record_writer is None
                                 and not self._manual_stop
                                 and bool(self.schedule_enabled_var.get())
                                 and self._schedule_inside())
            want_decode = (self.record_writer is not None
                           or self._video_window_open
                           or sched_wants_frame)
            # Chế độ chỉ XEM / chờ tự ghi (không ghi): bỏ frame cũ, giải mã
            # đúng frame mới nhất. Nếu decode cả loạt frame dồn trong queue
            # (mạng đến theo cụm), GUI bị treo 30-45 ms mỗi lần -> hình giật,
            # chuột lag. Khi đang ghi thì phải decode đủ mọi frame.
            newest_only = want_decode and self.record_writer is None

            pending = []
            try:
                while True:
                    pending.append(self.link.frames.get_nowait())
            except queue.Empty:
                pass
            received = len(pending)
            if received:
                # Đọc kích thước từ header frame mới nhất kể cả khi không
                # decode (cửa sổ video đóng) -> log luôn có WxH thật.
                try:
                    dims = _jpeg_dimensions(pending[-1])
                except Exception:
                    dims = None
                if dims:
                    self.last_frame_size = dims

            # Mất video -> bỏ frame còn trong queue KHI KHÔNG ghi MP4 (tránh
            # "ảnh ma" trên UI); nếu đang ghi thì vẫn decode + ghi nốt các
            # frame trọn vẹn đã nhận để không mất dữ liệu cuối trước khi đứt.
            if not self.link.video_connected and self.record_writer is None:
                pending = []
            if not want_decode:
                pending = []                      # chỉ đếm, không decode
            elif newest_only and received > 1:
                pending = pending[-1:]            # giữ frame mới nhất

            shown = 0
            for data in pending:
                try:
                    np_arr = np.frombuffer(data, dtype=np.uint8)
                    frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
                except Exception as exc:          # ảnh hỏng/không đủ bộ nhớ
                    self._log(f"Warning: JPEG decode failed ({exc})")
                    continue
                if frame is not None:
                    # Khi đã mất kết nối và đang ghi: vẫn ghi MP4 nhưng không
                    # thay ảnh hiển thị (UI đang báo chờ kết nối lại).
                    if self.link.video_connected:
                        self.last_frame = frame
                        shown += 1
                    self._record_frame(frame)
                else:
                    self._log("Warning: could not decode JPEG")
            if shown:
                self._new_frame = True

            if received:
                self.frame_count += received
                now = time.time()
                if now - self._fps_t0 >= 1.0:
                    self.fps_measured = self.frame_count / (now - self._fps_t0)
                    self.frame_count = 0
                    self._fps_t0 = now
                    # Ưu tiên frame đã decode; nếu cửa sổ video đóng thì dùng
                    # kích thước JPEG/STAT gần nhất, tránh log "Video 0x0".
                    if self.last_frame is not None:
                        h, w = self.last_frame.shape[:2]
                        res_text = f"{w}x{h}"
                    elif self.last_frame_size is not None:
                        res_text = f"{self.last_frame_size[0]}x{self.last_frame_size[1]}"
                    elif self.last_stat_res:
                        res_text = self.last_stat_res
                    else:
                        res_text = "?x?"
                    rec = (f" | REC {self.record_frames} frame"
                           if self.record_writer is not None else "")
                    self._log(f"[{time.strftime('%H:%M:%S')}] Video {res_text} | {self.fps_measured:4.1f} fps | "
                              f"control: {'OK' if self.link.ctrl_connected else 'not connected'}"
                              f"{rec}")

            if self._video_window_open:
                try:
                    if cv2.getWindowProperty(
                            VIDEO_WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                        self._video_window_open = False
                    else:
                        # waitKey phải gọi MỌI vòng để cửa sổ OpenCV xử lý
                        # sự kiện/phím; imshow + pipeline ảnh CHỈ chạy khi có
                        # frame mới (~10 lần/giây) thay vì ~100 lần/giây như
                        # trước — giảm mạnh CPU khi bật CLAHE/sharpen.
                        key = cv2.waitKey(1) & 0xFF
                        if self._new_frame:
                            self._new_frame = False
                            display_frame = (
                                self.last_frame
                                if self.last_frame is not None
                                else self._waiting_frame)
                            try:
                                pc_img = self._display_image(display_frame)
                            except Exception:
                                pc_img = display_frame
                            cv2.imshow(VIDEO_WINDOW, pc_img)
                        if key == ord("q"):
                            reschedule = False
                            self.on_close()
                except cv2.error:
                    self._video_window_open = False
        except Exception as exc:
            # Không để một exception lạ giết vòng lặp: ghi log rồi chạy tiếp
            try:
                self._log(f"Update loop error: {exc}")
            except Exception:
                pass
        finally:
            if reschedule and not self._closing:
                # 10 ms khi đang xem/ghi (mượt), 30 ms khi rảnh (đỡ CPU và đỡ
                # đánh thức Tk 100 lần/giây). Vẫn đủ nhanh cho PING/CFG.
                busy = (self._video_window_open
                        or self.record_writer is not None
                        or not self.link.frames.empty())
                try:
                    self.root.after(10 if busy else 30, self._pump)
                except tk.TclError:
                    pass      # cửa sổ Tk đã bị huỷ

    def _open_video_window(self):
        if self._closing or self._video_window_open:
            return
        try:
            cv2.namedWindow(VIDEO_WINDOW, cv2.WINDOW_NORMAL)
            self._video_window_open = True
            display_frame = (self.last_frame if self.last_frame is not None
                             else self._waiting_frame)
            try:
                display_frame = self._display_image(display_frame)
            except Exception:
                pass
            cv2.imshow(VIDEO_WINDOW, display_frame)
            cv2.waitKey(1)
        except cv2.error as exc:
            self._video_window_open = False
            self._set_status_async(f"Cannot open video window: {exc}")

    def on_close(self):
        if self._closing:
            return
        self._stop_record("application closed")   # finalize MP4 before exit
        # Lưu lại thông số đang chỉnh trước khi đóng cửa sổ.
        self._save_settings()
        self._closing = True
        # Huỷ lệnh gửi đang chờ: nếu không, after_cancel sẽ gọi apply() trên
        # widget đã bị destroy -> TclError
        if self._send_job is not None:
            try:
                self.root.after_cancel(self._send_job)
            except tk.TclError:
                pass
            self._send_job = None
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass
        self.root.destroy()


def main():
    _console_log(f"ESP32-CAM client starting — video :{SERVER_PORT}, "
                 f"control :{CONTROL_PORT}, UDP discovery :{UDP_BROADCAST_PORT}")
    root = tk.Tk()
    link = CameraLink(status_cb=lambda text: None)
    panel = ControlPanel(root, link)
    root.protocol("WM_DELETE_WINDOW", panel.on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
