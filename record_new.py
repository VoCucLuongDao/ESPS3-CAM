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
import queue
import socket
import struct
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
    # Mặc định chất lượng cao cho HD (1280x720, q8): chỉnh rất nhẹ để giữ chi
    # tiết, không tạo quầng hay khuếch đại hạt như preset low-light cũ.
    "hd":        _preset(pc_denoise=10, pc_clarity=15, pc_sharpen=25,
                         pc_clahe=0),
    "clarity":   _preset(pc_clarity=30, pc_sharpen=40, pc_denoise=20,
                         pc_clahe=1),
    "sharpen":   _preset(pc_clarity=30, pc_sharpen=80, pc_denoise=15,
                         pc_clahe=1),
    # Tùy chọn cho cảnh rất tối (không phải mặc định): nâng sáng bằng
    # gamma/độ sáng + khử nhiễu trước khi tăng nét. Tắt CLAHE vì clipLimit 2.5
    # khuếch đại mất màu/nhiễu ô vuông thành quầng loang và hạt thô.
    "low-light": _preset(pc_bright=8, pc_gamma=88, pc_denoise=28,
                         pc_clarity=15, pc_sharpen=25, pc_clahe=0),
    "denoise":   _preset(pc_denoise=60, pc_clarity=15, pc_sharpen=20),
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
    ("pc_bright",   "Brightness",       -64,  64,   0),
    ("pc_contrast", "Contrast %",        50, 200, 100),
    ("pc_gamma",    "Gamma %",           40, 250, 100),
    ("pc_clarity",  "Clarity %",          0, 100,  15),
    ("pc_sharpen",  "Sharpen %",          0, 150,  25),
    ("pc_denoise",  "Denoise %",          0, 100,  10),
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

# name, nhãn hiển thị, min, max, mặc định
# Quality-first HD defaults (OV2640 on this board, weak 2.4 GHz link):
# 1280x720 + q8 keeps clear detail (~58 KB/frame, ~2 fps on this link);
# sensor sharpness +1 is real via the OV2640 DSP block (0x92/0x93);
# brightness +2 / AE +2 lift the dim scene; gain ceiling 2 = 8x (COM9[7:5],
# driver default per OV2640 app note §14.4) instead of 6 = 128x, because max
# gain causes the coloured horizontal noise bands seen in a dark room.
# Contrast 0 / saturation 1 avoid crushed shadows and chroma noise. Denoise is
# still ignored by the OV2640 driver; PC bilateral does it client-side.
SLIDERS = [
    ("brightness", "Brightness", -2, 2, 2),
    ("contrast", "Contrast", -2, 2, 0),
    ("saturation", "Saturation", -2, 2, 1),
    ("sharpness", "Sharpness (sensor DSP)", -2, 2, 1),
    ("denoise", "Denoise (0-8, OV2640 n/a)", 0, 8, 0),
    ("ae_level", "AE compensation", -2, 2, 2),
    ("gainceiling", "Gain ceiling (0-6)", 0, 6, 2),
    ("quality", "JPEG quality (0 = best)", 0, 63, 8),
    ("aec_value", "Manual exposure", 0, 1200, 400),
    ("agc_gain", "Manual gain", 0, 30, 0),
    ("fps", "FPS target (capture pacing)", 1, 20, 20),
]

DEFAULTS = {name: default for name, _, _, _, default in SLIDERS}
DEFAULTS.update({
    "framesize": 13, "wb_mode": 0, "effect": 0,
    "hmirror": 0, "vflip": 0, "aec": 1, "agc": 1,
    "bpc": 1, "wpc": 1, "lenc": 1, "raw_gma": 1,
    "crop_left": 0, "crop_right": 0, "crop_top": 0, "crop_bottom": 0,
})

# Cửa sổ RAW trên cảm biến (digital zoom): cắt viền 4 cạnh, tính bằng pixel
# của khung ra. Tổng 2 cạnh đối diện luôn nhỏ hơn resolution hiện tại; phần
# còn lại được firmware phóng to đúng bằng resolution nên ảnh không đổi cỡ.
# Thứ tự hiển thị: Left, Right, Top, Bottom. Mặc định Left/Top = 0,
# Right/Bottom = giới hạn tối đa (DSP phóng phần còn lại lại đúng resolution),
# và luôn giữ Left < Right, Top < Bottom (xem _enforce_crop_pair).
CROP_SIDES = [
    ("crop_left",   "Left"),
    ("crop_right",  "Right"),
    ("crop_top",    "Top"),
    ("crop_bottom", "Bottom"),
]

# Miền giá trị hợp lệ của MỌI tham số gửi xuống ESP32.
# Phải khớp bảng s_cfg_fields trong src/esp_network.c: client kẹp lại lần nữa
# để một lỗi UI (ô nhập trống, số lạ...) không bao giờ gửi giá trị sai.
SEND_LIMITS = {
    "brightness": (-2, 2), "contrast": (-2, 2), "saturation": (-2, 2),
    "sharpness": (-2, 2), "ae_level": (-2, 2), "denoise": (0, 8),
    "quality": (0, 63), "framesize": (0, 13), "gainceiling": (0, 6),
    "wb_mode": (0, 4), "effect": (0, 6), "hmirror": (0, 1), "vflip": (0, 1),
    "aec": (0, 1), "agc": (0, 1), "aec_value": (0, 1200), "agc_gain": (0, 30),
    "bpc": (0, 1), "wpc": (0, 1), "lenc": (0, 1), "raw_gma": (0, 1),
    "fps": (1, 20),
    "crop_left": (0, 800), "crop_right": (0, 800),
    "crop_top": (0, 600), "crop_bottom": (0, 600),
}

CTRL_LINE_MAX = 500        # CTRL_RX_MAX bên firmware là 512
CTRL_IDLE_PING = 5.0       # giây không nhận gì -> gửi PING
CTRL_DEAD_AFTER = 20.0     # giây không nhận gì -> coi như kênh đã chết
VIDEO_STALL_TIMEOUT = 15.0 # giây không có byte nào -> ngắt để ESP32 nối lại
FRAME_QUEUE_MAX = 3


def _console_log(text):
    """In log ra console (stdout) kèm timestamp. GUI log (_log/_status)
    vẫn giữ nguyên; hàm này chỉ để nhìn log khi chạy từ terminal."""
    print(f"[{time.strftime('%H:%M:%S')}] {text}", flush=True)

# Gửi cấu hình: gom thay đổi trong SEND_DEBOUNCE_MS, và 2 lần gửi liên tiếp
# phải cách nhau ít nhất SEND_MIN_INTERVAL giây để không dội lệnh CFG xuống ESP32
# khi người dùng kéo thanh trượt liên tục.
SEND_DEBOUNCE_MS = 150
SEND_MIN_INTERVAL = 1.0

# Lưu cấu hình UI (tham số cảm biến + xử lý ảnh PC) ra JSON để lần mở sau giữ
# nguyên thông số. Có thể ghi đè đường dẫn bằng ESP32CAM_SETTINGS_FILE.
SETTINGS_VERSION = 4        # tăng khi đổi bộ mặc định để bỏ qua file cấu hình cũ
SETTINGS_FILE = os.environ.get(
    "ESP32CAM_SETTINGS_FILE",
    os.path.join(os.path.dirname(os.path.abspath(__file__)),
                 "record_settings.json"))
SETTINGS_SAVE_DEBOUNCE_MS = 400


# --------------------------------------------------------------------------
# Xử lý ảnh phía client
# --------------------------------------------------------------------------
def _unsharp_gray(gray, sigma, amount):
    """Unsharp mask trên ảnh xám (kênh L): làm nét mà không lệch màu."""
    blur = cv2.GaussianBlur(gray, (0, 0), sigma)
    return cv2.addWeighted(gray, 1.0 + amount, blur, -amount, 0)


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


def _luma_adjust(frame, clahe=False, gamma_pct=100, clarity=0.0, sharpen=0.0):
    """Các phép chỉnh độ sáng/độ rõ chỉ tác động kênh L (LAB).

    - gamma < 100%: sáng hơn (không kéo lệch màu như LUT trên cả BGR),
    - CLAHE: cân bằng sáng cục bộ, cứu vùng tối,
    - clarity: unsharp bán kính lớn -> tăng tương phản cục bộ, ảnh "trong" hơn,
    - sharpen: unsharp bán kính nhỏ -> làm nét chi tiết.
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
        luma = _unsharp_gray(luma, 3.0, clarity)
    if sharpen > 0:
        luma = _unsharp_gray(luma, 1.0, sharpen)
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


@lru_cache(maxsize=4)
def _pc_clahe():
    return cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))


def apply_pc_image(frame, p):
    """Pipeline xử lý phía PC. p là dict các tham số pc_* (xem PC_SLIDERS).

    Thứ tự: crop mép ống kính -> khử nhiễu giữ cạnh -> sáng/tương phản ->
    gamma + CLAHE + clarity + sharpen (một lần chuyển LAB, chỉ sửa kênh L).
    Denoise đứng trước bước tăng sáng để không khuếch đại nhiễu; sharpen đứng
    cuối để không bị các bước sau làm mờ lại.
    """
    if frame is None:
        return frame

    try:
        img = frame

        # 1. Cắt viền: ống kính 160° làm mép phóng đại + méo barrel nặng
        crop = int(p.get("pc_crop", 0))
        if crop > 0:
            h, w = img.shape[:2]
            cut = int(min(h, w) * crop / 200)   # % tính trên TỪNG phía
            if cut > 0:
                img = img[cut:h - cut, cut:w - cut]

        # 2. Khử nhiễu giữ cạnh (bilateral): sạch nhiễu nhưng không nhoè mép
        #    như Gaussian. sigmaColor tăng theo thanh trượt, bán kính cố định 5
        #    để chi phí ổn định (~8 ms/frame XGA).
        denoise = int(p.get("pc_denoise", 0))
        if denoise > 0:
            img = cv2.bilateralFilter(img, 5, 10 + denoise * 0.5, 15)

        # 3. Sáng / tương phản
        bright = int(p.get("pc_bright", 0))
        contrast = int(p.get("pc_contrast", 100))
        if bright != 0 or contrast != 100:
            img = cv2.convertScaleAbs(img, alpha=contrast / 100.0, beta=bright)

        # 4. Gamma + CLAHE + clarity + sharpen trên kênh L (không lệch màu)
        img = _luma_adjust(
            img,
            clahe=bool(int(p.get("pc_clahe", 0))),
            gamma_pct=int(p.get("pc_gamma", 100)),
            clarity=max(0, int(p.get("pc_clarity", 0))) / 100.0 * 1.2,
            sharpen=max(0, int(p.get("pc_sharpen", 0))) / 100.0)

        return img
    except cv2.error:
        return frame          # lỗi xử lý -> trả ảnh gốc, không làm chết UI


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
    """Đọc [uint32 len][JPEG] từ socket, giữ lại byte dư.

    Firmware gửi `AUTH_OK\\n` rồi bắn frame ngay; hai thứ này có thể nằm chung
    MỘT TCP segment. Nếu bỏ phần dư sau '\\n' thì 4 byte header bị lệch -> đọc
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


class CameraLink:
    def __init__(self, status_cb):
        self.frames = queue.Queue(maxsize=FRAME_QUEUE_MAX)
        self.status_cb = status_cb        # callback(text) cập nhật thanh trạng thái
        self.ctrl_sock = None
        self.ctrl_lock = threading.Lock()
        self.video_connected = False
        self.esp_ip = None           # IP ESP32 đã quét/accept (để lưu và hiển thị)
        self.ctrl_connected = False
        self.need_sync = False        # True khi cần đẩy lại toàn bộ cấu hình
        self.on_ctrl_line = None      # callback(text) cho mỗi dòng ESP32 trả về
        self.last_ctrl_rx = 0.0       # thời điểm nhận dữ liệu cuối trên kênh 1558
        self._ping_sent = 0.0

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
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass

    @staticmethod
    def _get_local_ip():
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("8.8.8.8", 80))
            ip = s.getsockname()[0]
            s.close()
            return ip
        except OSError:
            return "127.0.0.1"

    @staticmethod
    def _recv_exact(conn, n):
        return _recv_exact_into(conn, n)

    def start(self):
        threading.Thread(target=self._udp_scan, daemon=True).start()
        threading.Thread(target=self._udp_discovery, daemon=True).start()
        threading.Thread(target=self._video_server, daemon=True).start()
        threading.Thread(target=self._ctrl_server, daemon=True).start()

    # -- Quét IP ESP32 qua UDP broadcast "ESP32 <ip> <port>" (fw gửi mỗi 5 s) --
    def _udp_scan(self):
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
                except OSError:
                    break
                text = data.decode(errors="ignore").strip()
                if text.startswith("ESP32 "):
                    parts = text.split()
                    if len(parts) >= 2:
                        ip = parts[1]
                        if ip != self.esp_ip:
                            self.esp_ip = ip
                            self._status(f"Quét được ESP32 IP: {ip}")
        except OSError as exc:
            self._status(f"UDP scan error: {exc}")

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
                        try:
                            tmp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                            tmp.connect(addr)
                            reply_ip = tmp.getsockname()[0]
                            tmp.close()
                        except OSError:
                            pass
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
                        try:
                            sock.sendto(f"KEY-IP {local_ip}".encode(),
                                        ("255.255.255.255", UDP_BROADCAST_PORT))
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
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass

    # -- 2. TCP video --
    def _video_server(self):
        while True:
            srv = None
            try:
                srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                srv.bind((SERVER_IP, SERVER_PORT))
                srv.listen(1)
                self._status(f"Waiting for video on port {SERVER_PORT}...")
            except OSError as exc:
                self._status(f"Cannot open video port {SERVER_PORT}: {exc} "
                             f"(is another program using it?) — retrying in 5 s")
                if srv is not None:
                    srv.close()
                time.sleep(5.0)
                continue

            while True:
                try:
                    conn, addr = srv.accept()
                except OSError as exc:
                    self._status(f"Video accept error: {exc}")
                    break
                threading.Thread(target=self._video_session, args=(conn, addr),
                                 daemon=True).start()

            srv.close()
            time.sleep(2.0)

    def _video_session(self, conn, addr):
        try:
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

            self.video_connected = True
            self.esp_ip = addr[0]      # lưu IP ESP32 để hiển thị/dùng lại
            self._status(f"Video connected from ESP32 {addr[0]} (saved)")

            # Byte nằm sau '\n' (đầu frame kế tiếp) phải được giữ lại, không
            # được vứt — xem _StreamReader.
            nl = auth.find(b"\n")
            reader = _StreamReader(conn, auth[nl + 1:] if nl >= 0 else b"")

            bad_frames = 0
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

                # Chỉ nhận frame JPEG hợp lệ. Một frame thiếu SOI/EOI (driver
                # cắt cụt khi link chậm / cảm biến lỗi) nếu đưa vào OpenCV sẽ
                # decode ra ảnh rác (dải xanh/tím, bóng mờ) hoặc None. Bỏ ngay
                # tại đây để UI không bao giờ hiển thị ảnh hỏng.
                if (len(payload) < 4
                        or payload[:2] != b"\xff\xd8"
                        or payload[-2:] != b"\xff\xd9"):
                    bad_frames += 1
                    if bad_frames == 1 or bad_frames % 50 == 0:
                        self._status(f"Dropped corrupt JPEG frame "
                                     f"({bad_frames} total, {len(payload)} B)")
                    continue

                try:
                    self.frames.put_nowait(payload)
                except queue.Full:
                    # Bỏ frame cũ nhất rồi thử lại; vẫn đầy thì bỏ frame mới
                    try:
                        self.frames.get_nowait()
                        self.frames.put_nowait(payload)
                    except (queue.Empty, queue.Full):
                        pass
        except socket.timeout:
            self._status(f"No video data for {VIDEO_STALL_TIMEOUT:.0f} s — "
                         f"disconnecting so ESP32 can reconnect")
        except OSError as exc:
            self._status(f"Video session error: {exc}")
        except Exception as exc:        # lỗi lạ không được làm chết tiến trình
            self._status(f"Unknown video session error: {exc}")
        finally:
            self.video_connected = False
            # Bỏ mọi frame còn trong queue của phiên cũ. Nếu giữ lại, sau khi
            # ESP32 nối lại UI có thể decode frame cuối (ảnh cũ/hỏng) và hiển
            # thị như ảnh mới — đúng kiểu "ảnh ma" (ghosting) khi mất kết nối.
            try:
                while True:
                    self.frames.get_nowait()
            except queue.Empty:
                pass
            try:
                conn.close()
            except OSError:
                pass
            self._status("Video disconnected; waiting for ESP32 to reconnect...")

    # -- 3. TCP control --
    def _ctrl_server(self):
        while True:
            srv = None
            try:
                srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                srv.bind((SERVER_IP, CONTROL_PORT))
                srv.listen(1)
            except OSError as exc:
                self._status(f"Cannot open control port {CONTROL_PORT}: {exc} "
                             f"(is another program using it?) — retrying in 5 s")
                if srv is not None:
                    srv.close()
                time.sleep(5.0)
                continue

            while True:
                try:
                    conn, addr = srv.accept()
                except OSError as exc:
                    self._status(f"Control connection accept error: {exc}")
                    break
                threading.Thread(target=self._ctrl_session, args=(conn, addr),
                                 daemon=True).start()

            srv.close()
            time.sleep(2.0)

    def _ctrl_session(self, conn, addr):
        with self.ctrl_lock:
            old = self.ctrl_sock
            self.ctrl_sock = conn
            self.ctrl_connected = True
        # Chỉ giữ một phiên control. Nếu ESP32 mở kết nối mới trước khi phiên
        # cũ kịp đóng, đóng socket cũ để thread cũ thoát và không ghi đè trạng
        # thái của phiên mới.
        if old is not None and old is not conn:
            try:
                old.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                old.close()
            except OSError:
                pass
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
            self._status(f"Control channel error: {exc}")
        finally:
            closed_current = False
            with self.ctrl_lock:
                if self.ctrl_sock is conn:
                    self.ctrl_sock = None
                    self.ctrl_connected = False
                    closed_current = True
            try:
                conn.close()
            except OSError:
                pass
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
                self.last_ctrl_rx = time.time()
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
                self.last_ctrl_rx = time.time()
                _console_log(f"TX> {text.strip()}")
                return True
            except OSError as exc:
                self._status(f"Command send failed: {exc}")
                return False

    def ctrl_watchdog(self):
        """Gửi PING khi kênh im lặng; cắt kênh nếu mất phản hồi quá lâu.
        Gọi từ main thread (vòng _pump)."""
        if not self.ctrl_connected:
            return
        idle = self.ctrl_idle_seconds()
        if idle >= CTRL_DEAD_AFTER:
            self._status("Control channel is unresponsive — closing it so ESP32 can reconnect")
            self.ctrl_abort()
        elif idle >= CTRL_IDLE_PING and time.time() - self._ping_sent >= CTRL_IDLE_PING:
            self._ping_sent = time.time()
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
        self.filter_mode = DEFAULT_FILTER_MODE
        self._applying_preset = False   # preset đang ghi giá trị, không phải user
        self.frame_count = 0
        self.fps_measured = 0.0
        self._fps_t0 = time.time()
        self._send_job = None
        self._save_job = None
        self._last_send = 0.0     # time.monotonic() của lần gửi CFG gần nhất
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

        # Mọi thay đổi được gửi tự động (~150 ms) nên nút này chỉ là "gửi lại
        # toàn bộ" khi cần (ví dụ sau khi ESP32 vừa khởi động lại).
        ttk.Button(buttons, text="Show video",
                   command=self._open_video_window).pack(side="left")
        ttk.Button(buttons, text="Send", command=self.apply).pack(side="left")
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
                self._schedule_send()

            scale = ttk.Scale(row, from_=lo, to=hi, orient="horizontal",
                              command=on_move)
            scale.set(default)
            scale.pack(side="left", fill="x", expand=True, padx=6)
            # Lưới an toàn: thả chuột / nhả phím cũng gửi ngay, kể cả khi nền
            # tảng không phát `command` cho lần thay đổi cuối.
            scale.bind("<ButtonRelease-1>", lambda _e: self._schedule_send())
            scale.bind("<KeyRelease>", lambda _e: self._schedule_send())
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

        # ---- Crop RAW trên cảm biến (digital zoom): nhập số pixel mỗi cạnh ----
        row = ttk.Frame(tab)
        row.pack(fill="x", pady=(2, 0))
        ttk.Label(row, text="Crop (px)", width=27).pack(side="left")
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
                            command=self._schedule_send).pack(anchor="w", pady=1)

        # Cột trái: flip / mirror và auto exposure / gain.
        add_check(col_a, "hmirror", "Horizontal mirror")
        add_check(col_a, "vflip", "Vertical flip")
        add_check(col_a, "aec", "Auto Exposure (AEC)")
        add_check(col_a, "agc", "Auto Gain (AGC)")

        # Cột phải: hiệu chỉnh điểm ảnh.
        add_check(col_b, "bpc", "BPC — black pixel correction")
        add_check(col_b, "wpc", "WPC — white pixel correction")
        add_check(col_b, "lenc", "LENC — lens shading correction")
        add_check(col_b, "raw_gma", "Gamma RAW")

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
        self.combos["wb_mode"].bind("<<ComboboxSelected>>", lambda _e: self._schedule_send())

        row = ttk.Frame(combos)
        row.pack(side="left", fill="x", expand=True)
        ttk.Label(row, text="Color effect", width=14).pack(side="left")
        self.combos["effect"] = ttk.Combobox(row, state="readonly", width=18,
                                             values=[f"{n}" for n, _ in EFFECTS])
        self.combos["effect"].current(0)
        self.combos["effect"].pack(side="left")
        self.combos["effect"].bind("<<ComboboxSelected>>", lambda _e: self._schedule_send())

        # Gửi tự động: bất kỳ thay đổi nào của checkbox (kể cả do code đặt giá
        # trị, không chỉ khi bấm chuột) đều lên lịch gửi cấu hình.
        for var in self.checks.values():
            var.trace_add("write", lambda *_a: self._schedule_send())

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
        """Giá trị lớn nhất cho 1 cạnh: toàn résolution (theo yêu cầu).
        Right default = width, Bottom default = height."""
        w, h = self._resolution_dims()
        full = w if name in ("crop_left", "crop_right") else h
        return max(0, full)

    def _crop_int(self, name):
        """Đọc ô nhập crop; ô trống / sai định dạng coi như 0."""
        if getattr(self, "crop_vars", None) is None:
            return 0
        try:
            return int(self.crop_vars[name].get())
        except (ValueError, tk.TclError):
            return 0

    def _init_crop_defaults(self):
        """Mặc định Crop (px): Left/Top = 0, Right/Bottom = giới hạn tối đa
        (DSP phóng phần còn lại lại đúng resolution)."""
        self.crop_vars["crop_left"].set("0")
        self.crop_vars["crop_top"].set("0")
        self.crop_vars["crop_right"].set(str(self._crop_limit("crop_right")))
        self.crop_vars["crop_bottom"].set(str(self._crop_limit("crop_bottom")))

    def _enforce_crop_pair(self, a, b):
        """Đảm bảo 0 <= a < b <= limit cho cặp (Left, Right) / (Top, Bottom).

        b (Right/Bottom) là phía 'max': vượt limit thì lấy limit; nếu a >= b
        thì tăng b (nếu còn dư) hoặc hạ a để luôn a < b."""
        lim = self._crop_limit(a)
        va = min(max(0, self._crop_int(a)), lim)
        vb = min(max(0, self._crop_int(b)), lim)
        if va >= vb:
            if vb < lim:
                vb = min(lim, va + 1)
            else:
                va = max(0, vb - 1)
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
        """Hiển thị cửa sổ còn lại và mức phóng to (DSP tự phóng)."""
        if getattr(self, "crop_hint", None) is None:
            return      # ô nhập còn đang dựng
        w, h = self._resolution_dims()
        if not self._crop_enabled():
            self.crop_hint.config(text=f"Crop off → {w}×{h} (1.00×)")
            return
        keep_w = max(16, w - self._crop_int("crop_left")
                     - self._crop_int("crop_right"))
        keep_h = max(16, h - self._crop_int("crop_top")
                     - self._crop_int("crop_bottom"))
        zoom = max(w / keep_w, h / keep_h)
        self.crop_hint.config(
            text=f"Crop → {keep_w}×{keep_h} ({zoom:.2f}×)")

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
        self._schedule_send()

    def _on_crop_edited(self, name):
        """Kẹp giá trị vừa nhập theo limit và theo cặp đối (Left<Right,
        Top<Bottom), rồi cập nhật readout + gửi."""
        if name in ("crop_left", "crop_right"):
            self._enforce_crop_pair("crop_left", "crop_right")
        elif name in ("crop_top", "crop_bottom"):
            self._enforce_crop_pair("crop_top", "crop_bottom")
        else:
            self.crop_vars[name].set(str(min(max(0, self._crop_int(name)),
                                             self._crop_limit(name))))
        self._update_crop_hint()
        self._schedule_send()

    def _sync_crop_ui(self):
        """Kẹp toàn bộ ô crop theo resolution hiện tại, đảm bảo Left<Right
        và Top<Bottom, rồi vẽ lại readout."""
        if getattr(self, "crop_vars", None) is None:
            return
        for name, _label in CROP_SIDES:
            value = min(max(0, self._crop_int(name)), self._crop_limit(name))
            self.crop_vars[name].set(str(value))
        self._enforce_crop_pair("crop_left", "crop_right")
        self._enforce_crop_pair("crop_top", "crop_bottom")
        self._update_crop_hint()

    def _on_framesize_selected(self):
        # Resolution đổi -> giới hạn crop đổi theo (kẹp lại giá trị cũ).
        self._sync_crop_ui()
        self._schedule_send()

    # ---------- thu thập / gửi tham số ----------
    def _collect(self):
        params = {name: var.get() for name, var in self.vars.items()}
        fs = self.combos["framesize"].current()
        params["framesize"] = FRAME_SIZES[fs][1] if fs >= 0 else DEFAULTS["framesize"]
        params["wb_mode"] = self.combos["wb_mode"].current()
        params["effect"] = self.combos["effect"].current()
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
        return {
            "version": SETTINGS_VERSION,
            "sensor": sensor,
            "pc": pc,
            "filter": self.filter_mode,
            "crop_enabled": int(self._crop_enabled()),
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
        if not isinstance(data, dict):
            return False
        try:
            version = int(data.get("version", 1) or 1)
        except (TypeError, ValueError):
            return False
        # File cấu hình cũ (v1/v2: XGA/240x240/400x296, CLAHE mạnh, q26...) sẽ
        # kéo cấu hình sai xuống ESP32; bỏ qua để dùng default HD mới rồi ghi lại v3.
        if version < SETTINGS_VERSION:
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
        return True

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

    def _schedule_send(self):
        if self._building or self._closing:
            return
        self._schedule_save()
        if self._send_job is not None:
            self.root.after_cancel(self._send_job)
        self._send_job = self.root.after(SEND_DEBOUNCE_MS, self.apply)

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

        self._last_send = now
        try:
            params = self._collect()
        except Exception as exc:        # ô nhập rác không được làm sập UI
            self._set_status(f"Invalid value: {exc}")
            return
        if not self._crop_enabled():
            # Checkbox tắt: vẫn giữ giá trị trong UI/settings, nhưng gửi 0
            # xuống ESP32 để dùng lại toàn khung resolution.
            for name, _label in CROP_SIDES:
                params[name] = 0
        if not self.link.send_params(params):
            self._set_status("Control channel is not connected — parameters were not sent")
            return
        self._set_status("Configuration sent: " +
                         " ".join(f"{k}={v}" for k, v in list(params.items())[:4]) + " ...")

    def reset_defaults(self):
        for name, _, _, _, default in SLIDERS:
            self.vars[name].set(default)
            self.scales[name].set(default)
            self.value_labels[name].config(text=str(default))
        self.combos["framesize"].current(DEFAULTS["framesize"])
        self.combos["wb_mode"].current(0)
        self.combos["effect"].current(0)
        for name, var in self.checks.items():
            var.set(DEFAULTS[name])
        self.crop_enabled_var.set(1)
        self._init_crop_defaults()
        self._sync_crop_ui()
        self._sync_crop_state()
        self.filter_mode = DEFAULT_FILTER_MODE
        self.filter_combo.set(DEFAULT_FILTER_MODE)
        for name, var in self.pc_vars.items():
            var.set(PC_DEFAULTS[name])
            self.pc_scales[name].set(PC_DEFAULTS[name])
            self.pc_value_labels[name].config(text=str(PC_DEFAULTS[name]))
        self.pc_clahe_var.set(PC_CLAHE_DEFAULT)
        self._apply_filter_preset(DEFAULT_FILTER_MODE)
        self._schedule_save()
        self.apply()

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
        """Bật/tắt ghi video ra thư mục RECORD_DIR."""
        if self.record_writer is not None:
            self._stop_record("stopped by user")
        else:
            self._start_record()

    def _start_record(self):
        if self.last_frame is None:
            self._set_status("No frames received — cannot start recording")
            return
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
        # Dùng FPS đo được nếu đã ổn định (thiếu sáng nên FPS thật thường thấp
        # hơn mức đặt); nhờ vậy file MP4 phát đúng tốc độ thực tế.
        self.record_fps = (int(round(self.fps_measured))
                           if self.fps_measured >= 5 else target)
        self.record_frames = 0
        self.record_t0 = time.time()
        self._size_warned = False
        self.record_path = ""
        self.record_part = 1
        self.record_seg_frames = 0
        # Tên gốc chung cho mọi đoạn của lần ghi này (kèm mili giây cho khỏi trùng)
        self.record_base = time.strftime("esp32cam_%Y%m%d_%H%M%S") + \
            f"_{int(time.time() * 1000) % 1000:03d}"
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
        self._set_status(f"Recording to {RECORD_DIR} ({self.record_fps} fps{seg})")
        self._log(f"Recording: {self.record_path} ({w}x{h}, {self.record_fps} fps{seg})")

    def _open_writer(self, w, h):
        """Mở file MP4 mới; trả về True nếu thành công."""
        name = self.record_base or time.strftime("esp32cam_%Y%m%d_%H%M%S")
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
        """
        if self.record_writer is None:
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

    def _rotate_segment(self):
        """Chốt file hiện tại, mở file đoạn kế tiếp với cùng kích thước."""
        size = self.record_size
        prev = os.path.basename(self.record_path)
        self._close_writer()
        if size is None:
            return
        self.record_part += 1
        self.record_seg_frames = 0
        if not self._open_writer(*size):
            self._stop_record("could not open next segment")
            return
        self._log(f"Recording: {RECORD_SEGMENT_SECONDS} s reached -> new segment "
                  f"{os.path.basename(self.record_path)} (previous: {prev})")

    def _close_writer(self):
        if self.record_writer is not None:
            try:
                self.record_writer.release()
            except cv2.error:
                pass
            self.record_writer = None

    def _stop_record(self, reason):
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

        if self.record_frames == 0:
            # Không có frame nào -> xoá file rỗng, tránh để lại clip 0 giây
            try:
                os.remove(self.record_path)
            except OSError:
                pass
            self._log(f"Recording: no frames received ({reason}) -> removed empty file")
            self.record_path = ""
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
        if gain >= 480:
            notes.append("very high gain (noisy image) — add light or lower "
                         "'Gain ceiling' for a cleaner image")
        if rssi != 0 and rssi <= -75:
            notes.append("weak Wi-Fi signal; move closer to the router")
        if send >= 200:
            notes.append("slow frame transmission")
        if length >= 100000:
            notes.append("very large JPEG frames — increase 'JPEG quality' "
                         "(higher value) to reduce Wi-Fi load")

        tail = ("  → " + "; ".join(notes)) if notes else ""
        mode = "" if kv.get("stream", "1") == "1" else "  [waiting: no client → 1 fps]"
        res = f"  size={kv['res']}" if "res" in kv else ""
        return (f"fps={fps:.1f}  exp={int(exp)}/{int(maxexp) if maxexp else '?'} lines  "
                f"gain={kv.get('gain', '?')}  "
                f"len={int(length)} B  send={int(send)} ms  "
                f"rssi={int(rssi)} dBm  txp={int(txp) // 4 if txp else '?'} dBm  "
                f"heap={int(heap)} B{res}{tail}{mode}")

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

            # Kênh điều khiển im lặng quá lâu -> PING, hoặc cắt để ESP32 nối lại
            try:
                self.link.ctrl_watchdog()
            except Exception:
                pass

            # ESP32 vừa kết nối lại kênh điều khiển -> đẩy lại toàn bộ cấu hình
            if self.link.ctrl_connected and self.link.need_sync:
                self.link.need_sync = False
                self.apply()

            # Chỉ decode JPEG khi có nơi dùng frame: đang ghi MP4 hoặc cửa sổ
            # video đang mở. Không ai xem -> chỉ đếm frame cho FPS, tiết kiệm
            # ~5-15 ms CPU mỗi frame trên máy yếu.
            want_decode = (self.record_writer is not None
                           or self._video_window_open)
            # Chế độ chỉ XEM (không ghi): bỏ frame cũ, giải mã đúng frame mới
            # nhất. Nếu decode cả loạt frame dồn trong queue (mạng đến theo
            # cụm), GUI bị treo 30-45 ms mỗi lần -> hình giật, chuột lag.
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
                    self._log(f"Video {res_text} | {self.fps_measured:4.1f} fps | "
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
                                pc_img = apply_pc_image(display_frame,
                                                        self._pc_params())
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
                display_frame = apply_pc_image(display_frame, self._pc_params())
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
