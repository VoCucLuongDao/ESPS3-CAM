"""System tests: CFG coverage, stream framing, reconnect state, MP4 writer, filters."""
import os
import re
import socket
import struct
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

import numpy as np

# Same headless stubs as test_record_new_image.py (Tk/CV2 may be absent).
try:
    import tkinter as tk
    from tkinter import ttk
except ImportError:
    tk = types.ModuleType("tkinter")
    class _Dummy:
        def __init__(self, *args, **kwargs):
            pass
    ttk = types.ModuleType("tkinter.ttk")
    for _name in ("Frame", "Label", "Combobox", "Entry", "Scale",
                  "Checkbutton", "Button", "Separator", "Notebook",
                  "Canvas", "Scrollbar"):
        setattr(tk, _name, _Dummy)
        setattr(ttk, _name, _Dummy)
    tk.ttk = ttk
    tk.Tk = _Dummy
    import sys
    sys.modules["tkinter"] = tk
    sys.modules["tkinter.ttk"] = ttk

try:
    import cv2
    _REAL_CV2 = True
except ImportError:
    _REAL_CV2 = False
    cv2 = types.ModuleType("cv2")
    class _Error(Exception):
        pass
    cv2.error = _Error
    cv2.COLOR_BGR2LAB = 1
    cv2.COLOR_LAB2BGR = 2
    cv2.COLOR_BGR2YCrCb = 3
    cv2.COLOR_YCrCb2BGR = 4
    cv2.ROTATE_90_CLOCKWISE = 5
    cv2.ROTATE_180 = 6
    cv2.ROTATE_90_COUNTERCLOCKWISE = 7
    cv2.INTER_AREA = 8
    cv2.INTER_CUBIC = 9
    cv2.GaussianBlur = lambda img, *_a, **_k: img
    cv2.addWeighted = lambda img, *_a, **_k: img
    cv2.cvtColor = lambda img, code: img.copy()
    cv2.split = lambda img: (img[:, :, 0], img[:, :, 1], img[:, :, 2])
    cv2.merge = lambda parts: np.stack(parts, axis=2)
    cv2.bilateralFilter = lambda img, *_a, **_k: img
    cv2.convertScaleAbs = lambda img, **_k: img.copy()
    cv2.LUT = lambda img, _lut: img.copy()
    cv2.rotate = lambda img, code: img.copy()
    cv2.resize = lambda img, size, **_k: np.zeros(
        (size[1], size[0], img.shape[2]), dtype=img.dtype)
    cv2.createCLAHE = lambda **_k: types.SimpleNamespace(apply=lambda img: img)
    import sys
    sys.modules["cv2"] = cv2

import record_new

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _make_jpeg(w=32, h=24, value=128):
    img = np.full((h, w, 3), value, dtype=np.uint8)
    ok, buf = cv2.imencode(".jpg", img)
    assert ok
    return buf.tobytes()


class TcpPair:
    """Loopback TCP pair (server accept + client connect)."""

    def __init__(self):
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(1)
        self.addr = self.srv.getsockname()
        self.client = socket.create_connection(self.addr, timeout=5)
        self.srv.settimeout(5)
        self.server, _ = self.srv.accept()
        self.client.settimeout(5)
        self.server.settimeout(5)

    def close(self):
        for s in (self.client, self.server, self.srv):
            try:
                s.close()
            except OSError:
                pass


class CfgCoverageTests(unittest.TestCase):
    def test_every_firmware_cfg_key_is_sent_by_python(self):
        src = open(os.path.join(ROOT, "src", "esp_network.c"),
                   encoding="utf-8").read()
        block = src.split("s_cfg_fields[] = {", 1)[1].split("};", 1)[0]
        fw_keys = set(re.findall(r'\{"([a-z_0-9]+)"', block))
        py_keys = {send_key for *_rest, send_key in record_new.CFG_PARAMS}
        self.assertTrue(fw_keys)
        self.assertEqual(fw_keys, py_keys,
                         f"missing on PC: {fw_keys - py_keys}; "
                         f"unknown on FW: {py_keys - fw_keys}")

    def test_cfg_line_fits_protocol(self):
        line = "CFG " + " ".join(f"{k}={v}" for k, v in record_new.DEFAULTS.items())
        self.assertLessEqual(len(line) + 1, record_new.CTRL_LINE_MAX)

    def test_pc_image_params_never_sent_to_esp32(self):
        safe = record_new.CameraLink._clamp_params(
            {"brightness": 1, "pc_bright": 30, "pc_denoise": 50,
             "pc_clahe": 1, "crop_left": 10})
        self.assertEqual(set(safe), {"brightness", "crop_left"})

    def test_clamp_params_respects_limits(self):
        safe = record_new.CameraLink._clamp_params(
            {"quality": 999, "brightness": -99, "clkdiv": 9, "night": 7,
             "aec2": 5, "banding": -1})
        self.assertEqual(safe, {"quality": 63, "brightness": -2, "clkdiv": 7,
                                "night": 3, "aec2": 1, "banding": 0})

    def test_new_sensor_params_have_ui_controls(self):
        for key in ("clkdiv", "night"):
            self.assertIn(key, {n for n, *_ in record_new.SLIDERS})
        self.assertEqual(record_new.DEFAULTS["aec2"], 0)
        self.assertEqual(record_new.DEFAULTS["banding"], 0)


class StreamReaderTests(unittest.TestCase):
    def test_read_with_carry_and_peek(self):
        class Conn:
            def __init__(self, chunks):
                self.chunks = list(chunks)
            def recv_into(self, view, n):
                if not self.chunks:
                    return 0
                data = self.chunks.pop(0)[:n]
                view[:len(data)] = data
                if len(data) < n:
                    # put the remainder back
                    self.chunks.insert(0, data[len(data):])
                return len(data)

        r = record_new._StreamReader(Conn([b"cd", b"ef"]), b"ab")
        self.assertEqual(r.peek(2), b"ab")
        self.assertEqual(r.read(4), b"abcd")
        self.assertEqual(r.read(2), b"ef")
        self.assertIsNone(r.read(1))

    def test_hdr_constants_match_firmware(self):
        hdr = open(os.path.join(ROOT, "include", "esp_video_capture.h"),
                   encoding="utf-8").read()
        self.assertIn("#define FRAME_HDR_BYTES 8", hdr)
        self.assertEqual(record_new.VIDEO_HDR_BYTES, 8)


class VideoFramingTests(unittest.TestCase):
    def _start_session(self, link, client_sock):
        link._video_session(client_sock, ("127.0.0.1", 1234))

    def _serve_one_session(self, payload_builder):
        link = record_new.CameraLink(status_cb=lambda _t: None)
        link._conn_event.set()
        pair = TcpPair()

        def host():
            # PC side: send password, read AUTH_OK, then stream payload.
            line = b""
            while b"\n" not in line:
                line += pair.client.recv(64)
            self.assertIn(record_new.AUTH_PASSWORD.encode(), line)
            pair.client.sendall(b"AUTH_OK\n")
            payload_builder(pair.client)
            time.sleep(0.3)
            pair.client.close()

        t = threading.Thread(target=host, daemon=True)
        t.start()
        session = threading.Thread(target=self._start_session,
                                   args=(link, pair.server), daemon=True)
        session.start()
        return link, pair, t, session

    def test_seq_framing_accepts_new_format_and_drops_duplicates(self):
        jpeg = _make_jpeg()
        payload = b""
        for seq in (5, 6, 6, 7):
            body = struct.pack("<I", seq) + jpeg
            payload += struct.pack("<I", len(body)) + body
        link, pair, t, session = self._serve_one_session(
            lambda c: c.sendall(payload))
        t.join(timeout=5)
        session.join(timeout=5)
        pair.close()
        frames = []
        while not link.frames.empty():
            frames.append(link.frames.get_nowait())
        self.assertEqual(len(frames), 3)
        self.assertTrue(all(f[:2] == b"\xff\xd8" for f in frames))

    def test_legacy_format_and_corrupt_frame(self):
        jpeg = _make_jpeg()
        bad = b"\xff\xd8truncated"
        payload = (struct.pack("<I", len(jpeg)) + jpeg
                   + struct.pack("<I", len(bad)) + bad
                   + struct.pack("<I", len(jpeg)) + jpeg)
        link, pair, t, session = self._serve_one_session(
            lambda c: c.sendall(payload))
        t.join(timeout=5)
        session.join(timeout=5)
        pair.close()
        frames = []
        while not link.frames.empty():
            frames.append(link.frames.get_nowait())
        # Corrupt frame dropped, legacy frames kept.
        self.assertEqual(len(frames), 2)

    def test_new_session_replaces_old_without_ghost_state(self):
        link = record_new.CameraLink(status_cb=lambda _t: None)
        link._conn_event.set()
        # Fake old connection (not actually connected)
        old = socket.socket()
        link.video_conn = old
        link.video_connected = True
        pair = TcpPair()

        def host():
            line = b""
            while b"\n" not in line:
                line += pair.client.recv(64)
            pair.client.sendall(b"AUTH_OK\n")
            time.sleep(0.2)

        t = threading.Thread(target=host, daemon=True)
        t.start()
        server_sock = pair.server
        session = threading.Thread(target=self._start_session,
                                   args=(link, server_sock), daemon=True)
        session.start()
        deadline = time.time() + 3
        # Wait until new session has replaced the old connection (old sock
        # closed -> is OSError/EBADF for a raw socket object check).
        while time.time() < deadline:
            if link.video_conn is server_sock:
                break
            time.sleep(0.02)
        self.assertTrue(link.video_connected)
        self.assertIs(link.video_conn, server_sock)
        # Old connection must be closed by the new session.
        deadline = time.time() + 2
        while time.time() < deadline and old.fileno() != -1:
            time.sleep(0.02)
        self.assertEqual(old.fileno(), -1)
        t.join(timeout=3)
        session.join(timeout=3)
        pair.close()
        # Wait for the session thread's finally block to clear the state.
        deadline = time.time() + 2
        while time.time() < deadline and link.video_connected:
            time.sleep(0.02)
        self.assertFalse(link.video_connected)


class CtrlWatchdogTests(unittest.TestCase):
    def test_ping_does_not_count_as_receive(self):
        link = record_new.CameraLink(status_cb=lambda _t: None)
        link.ctrl_connected = True
        link.last_ctrl_rx = time.time() - 1.0
        called = []
        link.send_raw = lambda text: called.append(text) or True
        link.ctrl_watchdog()
        self.assertTrue(called)             # sends PING after idle
        # PING send must NOT refresh last_ctrl_rx: idle keeps growing.
        idle = link.ctrl_idle_seconds()
        self.assertGreater(idle, 0.9)

    def test_dead_channel_is_aborted(self):
        link = record_new.CameraLink(status_cb=lambda _t: None)
        link.ctrl_connected = True
        link.last_ctrl_rx = time.time() - (record_new.CTRL_DEAD_AFTER + 1)
        aborted = []
        link.ctrl_abort = lambda: aborted.append(True)
        link.ctrl_watchdog()
        self.assertTrue(aborted)

    def test_send_raw_does_not_touch_last_ctrl_rx(self):
        link = record_new.CameraLink(status_cb=lambda _t: None)
        pair = TcpPair()
        link.ctrl_sock = pair.client
        link.last_ctrl_rx = 123.0
        self.assertTrue(link.send_raw("STAT"))
        self.assertEqual(link.last_ctrl_rx, 123.0)
        self.assertGreater(link.last_ctrl_tx, 0)
        # server got the line
        self.assertEqual(pair.server.recv(64), b"STAT\n")
        pair.close()


class RecordWriterTests(unittest.TestCase):
    def _panel_with_writer(self, writer, size):
        panel = object.__new__(record_new.ControlPanel)
        panel.record_writer = writer
        panel.record_size = size
        panel.record_frames = 0
        panel.record_seg_frames = 0
        panel.record_seg_limit = 0
        panel._size_warned = False
        panel.record_path = ""
        panel._log = lambda _t: None
        panel._stop_record = lambda reason: setattr(panel, "record_writer", None)
        return panel

    def test_rejects_none_and_non_contiguous_and_counts(self):
        written = []
        writer = types.SimpleNamespace(write=lambda f: written.append(f))
        panel = self._panel_with_writer(writer, (8, 6))
        panel._record_frame(None)
        panel._record_frame(np.zeros((0, 0, 3), dtype=np.uint8))
        self.assertEqual(written, [])

        # Strided (non-contiguous) view must be made contiguous before write.
        base = np.zeros((12, 16, 3), dtype=np.uint8)
        view = base[::2, ::2]
        self.assertFalse(view.flags["C_CONTIGUOUS"])
        panel._record_frame(view)
        self.assertEqual(len(written), 1)
        self.assertTrue(written[0].flags["C_CONTIGUOUS"])
        self.assertEqual(written[0].shape, (6, 8, 3))
        self.assertEqual(panel.record_frames, 1)

    def test_size_change_is_resized(self):
        written = []
        writer = types.SimpleNamespace(write=lambda f: written.append(f))
        panel = self._panel_with_writer(writer, (16, 12))
        panel._record_frame(np.zeros((6, 8, 3), dtype=np.uint8))
        self.assertEqual(len(written), 1)
        self.assertEqual(written[0].shape, (12, 16, 3))
        self.assertTrue(panel._size_warned)

    @unittest.skipUnless(_REAL_CV2, "needs OpenCV VideoWriter")
    def test_mp4_remains_readable_after_size_change_and_corrupt_gap(self):
        tmp = tempfile.mkdtemp(prefix="esp32cam_test_")
        path = os.path.join(tmp, "rec.mp4")
        writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"),
                                 10.0, (64, 48))
        self.assertTrue(writer.isOpened())
        panel = self._panel_with_writer(writer, (64, 48))
        for i in range(5):
            panel._record_frame(np.full((48, 64, 3), i * 40, dtype=np.uint8))
        # Simulate resolution change mid-recording (ESP32 reboot / crop change)
        for i in range(5):
            panel._record_frame(np.full((24, 32, 3), 200, dtype=np.uint8))
        # Simulate bad frames in between (must be skipped, not corrupt file)
        panel._record_frame(None)
        panel._record_frame(np.zeros((0, 0, 3), dtype=np.uint8))
        writer.release()
        self.assertTrue(os.path.getsize(path) > 0)

        cap = cv2.VideoCapture(path)
        self.assertTrue(cap.isOpened())
        n = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            self.assertEqual(frame.shape, (48, 64, 3))
            n += 1
        cap.release()
        self.assertEqual(n, 10)
        self.assertEqual(panel.record_frames, 10)


class FilterImprovementTests(unittest.TestCase):
    def test_contrast_pivots_around_mid_gray(self):
        if not _REAL_CV2:
            return
        frame = np.full((16, 16, 3), 128, dtype=np.uint8)
        out = record_new.apply_pc_image(frame, {"pc_contrast": 150})
        # 128 stays ~128 (contrast pivots around mid-gray, not shifted).
        self.assertLessEqual(abs(int(out[0, 0, 0]) - 128), 2)
        frame2 = np.full((16, 16, 3), 200, dtype=np.uint8)
        out2 = record_new.apply_pc_image(frame2, {"pc_contrast": 150})
        self.assertGreater(int(out2[0, 0, 0]), 200)

    def test_sharpen_threshold_does_not_amplify_small_noise(self):
        if not _REAL_CV2:
            return
        rng = np.random.default_rng(0)
        noise = rng.integers(126, 130, size=(32, 32), dtype=np.uint8)
        out = record_new._unsharp_gray(noise, 1.0, 1.0, threshold=4.0)
        # All detail within +-3 of local mean is below threshold -> unchanged.
        self.assertTrue(np.array_equal(out, noise))

    def test_sharpen_threshold_keeps_edges(self):
        if not _REAL_CV2:
            return
        img = np.full((32, 32), 100, dtype=np.uint8)
        img[:, 16:] = 180
        out = record_new._unsharp_gray(img, 1.0, 1.0, threshold=2.0)
        # Unsharp overshoot: darker side of the edge gets darker, brighter
        # side gets brighter (edge contrast increased).
        self.assertLess(int(out[16, 15]), 100)
        self.assertGreater(int(out[16, 16]), 180)

    def test_sharpen_limit_suppresses_halo(self):
        if not _REAL_CV2:
            return
        img = np.full((32, 32), 40, dtype=np.uint8)
        img[:, 16:] = 220
        free = record_new._unsharp_gray(img, 1.0, 1.5, threshold=2.0)
        limited = record_new._unsharp_gray(img, 1.0, 1.5, threshold=2.0,
                                           limit=8.0)
        # Free unsharp overshoots strongly at the edge; limited clips it.
        self.assertGreater(abs(int(free[16, 15]) - 40),
                           abs(int(limited[16, 15]) - 40))
        self.assertGreaterEqual(int(limited[16, 15]), 40 - 8)
        self.assertLessEqual(int(limited[16, 16]), 220 + 8)

    def test_luma_adjust_two_pass_and_radius(self):
        if not _REAL_CV2:
            return
        img = np.full((48, 48, 3), 128, dtype=np.uint8)
        cv2.line(img, (8, 24), (40, 24), (200, 200, 200), 1)
        one = record_new._luma_adjust(img, sharpen=0.5, sharpen_threshold=1.0,
                                      sharpen_limit=32.0, sharpen_iters=1)
        two = record_new._luma_adjust(img, sharpen=0.5, sharpen_threshold=1.0,
                                      sharpen_limit=32.0, sharpen_iters=2,
                                      sharpen_radius=0.9)
        # Two-pass produces more contrast on the thin line than one-pass.
        self.assertNotEqual(int(one[24, 24, 0]), int(two[24, 24, 0]))

    def test_denoise_adaptive_kernel(self):
        if not _REAL_CV2:
            return
        img = np.full((24, 24, 3), 120, dtype=np.uint8)
        called = []
        orig = cv2.bilateralFilter

        def spy(src, d, *args, **kwargs):
            called.append(d)
            return orig(src, d, *args, **kwargs)

        with mock.patch.object(record_new.cv2, "bilateralFilter", spy):
            record_new._denoise_color(img, 10)
            record_new._denoise_color(img, 80)
        self.assertEqual(called, [3, 5])

    def test_settings_version_bumped(self):
        self.assertGreaterEqual(record_new.SETTINGS_VERSION, 9)


class ScheduleTests(unittest.TestCase):
    """System functions: daily recording windows + midnight split logic."""

    def test_parse_and_format_hm(self):
        self.assertEqual(record_new.parse_hm("09:30"), 570)
        self.assertEqual(record_new.parse_hm("9:5"), None)
        self.assertEqual(record_new.parse_hm("24:00"), None)
        self.assertEqual(record_new.parse_hm(""), None)
        self.assertEqual(record_new.format_hm(570), "09:30")
        self.assertEqual(record_new.format_hm(23 * 60 + 59), "23:59")

    def test_window_contains_normal_and_midnight(self):
        wc = record_new.window_contains
        # 09:00-15:00
        self.assertTrue(wc(540, 900, 540))
        self.assertTrue(wc(540, 900, 899.9))
        self.assertFalse(wc(540, 900, 900))
        self.assertFalse(wc(540, 900, 539.9))
        # 23:00-03:00 wraps midnight
        self.assertTrue(wc(1380, 180, 1380))
        self.assertTrue(wc(1380, 180, 1439.5))
        self.assertTrue(wc(1380, 180, 0))
        self.assertTrue(wc(1380, 180, 179.9))
        self.assertFalse(wc(1380, 180, 180))
        self.assertFalse(wc(1380, 180, 720))
        # start == end -> 24h
        self.assertTrue(wc(600, 600, 0))
        self.assertTrue(wc(600, 600, 1439))

    def test_window_tag_and_half(self):
        tag = record_new.window_tag
        half = record_new.window_half
        # 23:00-03:00 split at 00:00; 00:30 -> second half, 23:30 -> first
        self.assertEqual(tag(1380, 180, 1430), "23-24")
        self.assertEqual(tag(1380, 180, 30), "0-3")
        self.assertEqual(half(1380, 180, 1430), "first")
        self.assertEqual(half(1380, 180, 30), "second")
        # Non-wrapping window has no half
        self.assertEqual(half(540, 900, 600), "")
        self.assertEqual(tag(540, 900, 600), "9-15")
        self.assertEqual(tag(540, 1050, 600), "9-17h30")


class CropParamTests(unittest.TestCase):
    """Crop coordinates sanitized identically on PC and in firmware."""

    def test_sanitize_pairs_and_clamp(self):
        sc = record_new._sanitize_crop
        # Valid crop preserved
        self.assertEqual(sc(1280, 720, 100, 499, 100, 399),
                         (100, 499, 100, 399))
        # Reversed pair fixed (Left >= Right -> Right-1)
        self.assertEqual(sc(1280, 720, 500, 400, 0, 719),
                         (399, 400, 0, 719))
        # Right=0 with Left>0 -> 0 < 1
        self.assertEqual(sc(1280, 720, 1279, 0, 0, 719),
                         (0, 1, 0, 719))
        # Out of range clamps to width-1/height-1
        self.assertEqual(sc(1280, 720, -50, 99999, -10, 99999),
                         (0, 1279, 0, 719))
        # All zero = legacy full frame
        self.assertEqual(sc(1280, 720, 0, 0, 0, 0), (0, 1279, 0, 719))

    def test_resolution_change_resets_crop_defaults(self):
        # UI default crop depends on resolution: XGA 1024x768 -> Right 1023.
        self.assertEqual(record_new._framesize_shape(12), (1024, 768))
        self.assertEqual(record_new._framesize_shape(13), (1280, 720))
        g = record_new.sensor_crop_window(12, 0, 1023, 0, 767)
        self.assertTrue(g["full"])
        self.assertEqual((g["out_w"], g["out_h"]), (1024, 768))


class ApplyConfigTests(unittest.TestCase):
    """PC apply() sends the full sensor config and keeps it on failure."""

    def _fake_panel(self, send_ok=True):
        panel = object.__new__(record_new.ControlPanel)
        sent = []
        link = types.SimpleNamespace(need_sync=False)

        def send_params(params):
            sent.append(dict(params))
            return send_ok

        link.send_params = send_params
        link.send_raw = lambda t: True
        panel.link = link
        panel._closing = False
        panel._send_job = None
        panel._last_send = 0.0
        panel.root = types.SimpleNamespace(
            after=lambda *_a: None, after_cancel=lambda *_a: None)
        panel._set_status = lambda t: None
        panel._collect = lambda: dict(record_new.DEFAULTS)
        panel._crop_enabled = lambda: True
        panel._resolution_dims = lambda: (1280, 720)
        return panel, sent, link

    def test_apply_sends_all_sensor_params(self):
        panel, sent, link = self._fake_panel()
        panel.apply()
        self.assertEqual(len(sent), 1)
        self.assertEqual(set(sent[0]), set(record_new.DEFAULTS))
        self.assertEqual(len(sent[0]), 34)
        self.assertFalse(link.need_sync)

    def test_apply_failure_keeps_need_sync_and_allows_retry(self):
        panel, sent, link = self._fake_panel(send_ok=False)
        panel.apply()
        self.assertTrue(link.need_sync)      # will be re-sent on reconnect
        self.assertEqual(panel._last_send, 0.0)  # no send-rate throttle
        panel.link.send_params = lambda p: sent.append(dict(p)) or True
        panel.apply()                        # immediate retry allowed
        self.assertEqual(len(sent), 2)

    def test_apply_sends_full_frame_when_crop_disabled(self):
        panel, sent, _link = self._fake_panel()
        panel._crop_enabled = lambda: False
        panel._collect = lambda: dict(record_new.DEFAULTS,
                                      crop_left=100, crop_right=500,
                                      crop_bottom=50, crop_top=400)
        panel.apply()
        p = sent[0]
        self.assertEqual((p["crop_left"], p["crop_right"],
                          p["crop_bottom"], p["crop_top"]),
                         (0, 1279, 0, 719))


class RecordSegmentTests(unittest.TestCase):
    """MP4 segmentation: rotation on segment limit and empty-file cleanup."""

    def _panel(self, tmp):
        panel = object.__new__(record_new.ControlPanel)
        panel.record_writer = None
        panel.record_size = None
        panel.record_path = ""
        panel.record_frames = 0
        panel.record_seg_frames = 0
        panel.record_seg_limit = 0
        panel.record_fps = 10.0
        panel.record_part = 1
        panel.record_base = "segtest"
        panel.record_tag = ""
        panel.record_half = ""
        panel.record_window_id = None
        panel.record_t0 = time.time()
        panel._size_warned = False
        panel._log = lambda _t: None
        panel._set_status = lambda _t: None
        panel.record_btn = types.SimpleNamespace(config=lambda **_k: None)
        panel._manual_stop = False
        panel.schedule_enabled_var = types.SimpleNamespace(get=lambda: 0)
        panel._schedule_find_window = lambda: None
        panel._stop_record = types.MethodType(
            lambda self, reason, delete_empty=True: record_new.ControlPanel._stop_record(
                self, reason, delete_empty), panel)
        panel._close_writer = types.MethodType(
            record_new.ControlPanel._close_writer, panel)
        return panel

    @unittest.skipUnless(_REAL_CV2, "needs OpenCV VideoWriter")
    def test_segment_rotation_creates_new_valid_file(self):
        tmp = tempfile.mkdtemp(prefix="esp32cam_seg_")
        panel = self._panel(tmp)
        panel.record_base = os.path.join(tmp, "segtest")
        panel.record_fps = 10.0
        old_record_dir = record_new.RECORD_DIR
        record_new.RECORD_DIR = tmp
        try:
            panel.record_size = (64, 48)
            panel.record_seg_limit = 3
            self.assertTrue(panel._open_writer(64, 48))
            for i in range(6):
                panel._record_frame(np.full((48, 64, 3), i * 20, dtype=np.uint8))
            # Limit=3: frames 1-3 -> seg 1; rotating after frame 3 opens seg 2
            # for frames 4-6; rotating after frame 6 opens seg 3 (empty).
            self.assertEqual(panel.record_part, 3)
            self.assertTrue(os.path.exists(os.path.join(tmp, "segtest.mp4")))
            self.assertTrue(os.path.exists(os.path.join(tmp, "segtest_p2.mp4")))
            self.assertTrue(os.path.exists(os.path.join(tmp, "segtest_p3.mp4")))
            panel._stop_record("test")
            # Empty trailing segment is deleted on stop; valid segments stay.
            self.assertFalse(os.path.exists(os.path.join(tmp, "segtest_p3.mp4")))
            self.assertEqual(panel.record_part, 2)
            for name, expected in (("segtest.mp4", 3), ("segtest_p2.mp4", 3)):
                cap = cv2.VideoCapture(os.path.join(tmp, name))
                self.assertTrue(cap.isOpened(), name)
                n = 0
                while True:
                    ok, _ = cap.read()
                    if not ok:
                        break
                    n += 1
                cap.release()
                self.assertEqual(n, expected, name)
        finally:
            record_new.RECORD_DIR = old_record_dir

    @unittest.skipUnless(_REAL_CV2, "needs OpenCV VideoWriter")
    def test_empty_recording_file_removed(self):
        tmp = tempfile.mkdtemp(prefix="esp32cam_seg_")
        panel = self._panel(tmp)
        old_record_dir = record_new.RECORD_DIR
        record_new.RECORD_DIR = tmp
        try:
            panel._open_writer(64, 48)
            path = panel.record_path
            self.assertTrue(os.path.exists(path))
            panel._stop_record("test", delete_empty=True)
            self.assertFalse(os.path.exists(path))
        finally:
            record_new.RECORD_DIR = old_record_dir


if __name__ == "__main__":
    unittest.main()
