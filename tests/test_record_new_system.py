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
        # night=1: auto-frame-rate extra lines giam gain/nhieu khi thieu sang.
        self.assertEqual(record_new.DEFAULTS["night"], 1)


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
    def test_new_session_clears_stale_frames_and_guards_old_session(self):
        link = record_new.CameraLink(status_cb=lambda _t: None)
        link._conn_event.set()
        # A leftover frame from the previous session must not reach the new one.
        link.frames.put(b"stale-old-session")
        old = socket.socket()
        link.video_conn = old
        link.video_connected = True
        pair = TcpPair()
        jpeg = _make_jpeg()
        body = struct.pack("<I", 1) + jpeg
        payload = struct.pack("<I", len(body)) + body

        def host():
            line = b""
            while b"\n" not in line:
                line += pair.client.recv(64)
            pair.client.sendall(b"AUTH_OK\n")
            pair.client.sendall(payload)
            time.sleep(0.4)
            pair.client.close()

        t = threading.Thread(target=host, daemon=True)
        t.start()
        session = threading.Thread(target=self._start_session,
                                   args=(link, pair.server), daemon=True)
        session.start()
        t.join(timeout=5)
        session.join(timeout=5)
        pair.close()
        frames = []
        while not link.frames.empty():
            frames.append(link.frames.get_nowait())
        self.assertEqual(frames, [jpeg])
        self.assertNotIn(b"stale-old-session", frames)
        self.assertFalse(link.video_connected)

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


class RecordFpsChoiceTests(unittest.TestCase):
    def test_uses_measured_fps_even_below_five(self):
        self.assertEqual(record_new._choose_record_fps(2.6, 20), 3)
        self.assertEqual(record_new._choose_record_fps(3.26, 20), 3)
        self.assertEqual(record_new._choose_record_fps(8.4, 20), 8)

    def test_falls_back_to_target_when_unmeasured(self):
        self.assertEqual(record_new._choose_record_fps(0.0, 20), 20)
        self.assertEqual(record_new._choose_record_fps(-1.0, 15), 15)
        self.assertEqual(record_new._choose_record_fps(float("nan"), 12), 12)

    def test_clamps_to_one_through_thirty(self):
        self.assertEqual(record_new._choose_record_fps(0.2, 20), 1)
        self.assertEqual(record_new._choose_record_fps(99.0, 20), 30)
        self.assertEqual(record_new._choose_record_fps(0.0, 500), 30)
        self.assertEqual(record_new._choose_record_fps("bad", 0), 1)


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

    def test_clarity_limit_suppresses_halo(self):
        if not _REAL_CV2:
            return
        img = np.full((32, 32, 3), 40, dtype=np.uint8)
        img[:, 16:] = 220
        free = record_new._luma_adjust(img, clarity=1.5,
                                       clarity_threshold=2.0)
        limited = record_new._luma_adjust(img, clarity=1.5,
                                          clarity_threshold=2.0,
                                          clarity_limit=8.0)
        self.assertLess(int(free[16, 15, 0]), int(limited[16, 15, 0]))
        self.assertGreaterEqual(int(limited[16, 15, 0]), 40 - 12)
        self.assertLessEqual(int(limited[16, 16, 0]), 220 + 12)

    def test_apply_pc_image_guards_clarity(self):
        if not _REAL_CV2:
            return
        calls = []
        orig = record_new._unsharp_gray

        def spy(gray, sigma, amount, threshold=0.0, limit=0.0):
            calls.append((sigma, amount, threshold, limit))
            return orig(gray, sigma, amount, threshold=threshold, limit=limit)

        frame = np.full((16, 16, 3), 128, dtype=np.uint8)
        with mock.patch.object(record_new, "_unsharp_gray", spy):
            record_new.apply_pc_image(frame, {
                "pc_clarity": 20, "pc_sharpen": 55, "pc_denoise": 10,
            })
        self.assertGreaterEqual(len(calls), 2)
        sigma, amount, threshold, limit = calls[0]
        self.assertEqual(sigma, 3.0)
        self.assertAlmostEqual(amount, 0.20 * 1.2)
        self.assertAlmostEqual(threshold, 2.0 + 10 / 50.0)
        self.assertAlmostEqual(limit, 12.0 + 12.0 * 0.20)

    def test_center_detail_mask_prioritizes_center(self):
        if not _REAL_CV2:
            return
        mask = record_new._center_detail_mask(400, 1280)
        self.assertEqual(mask.shape, (400, 1280))
        self.assertEqual(mask.dtype, np.uint8)
        self.assertGreaterEqual(int(mask[200, 640]), 254)
        edge = int(mask[200, 0])
        corner = int(mask[0, 0])
        self.assertLess(edge, 150)
        self.assertLessEqual(abs(edge - corner), 40)
        vals = [int(mask[200, x])
                for x in (640, 720, 800, 900, 1000, 1100, 1200, 1279)]
        self.assertEqual(vals, sorted(vals, reverse=True))
        self.assertGreater(vals[0], vals[-1])

    def test_apply_pc_image_center_sharpened_more_than_edges(self):
        if not _REAL_CV2:
            return
        rng = np.random.default_rng(7)
        tex = rng.integers(80, 170, size=(160, 240), dtype=np.uint8)
        frame = cv2.cvtColor(tex, cv2.COLOR_GRAY2BGR)
        out = record_new.apply_pc_image(frame, {
            "pc_sharpen": 80, "pc_clarity": 25, "pc_denoise": 0,
        })
        src = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.float32)
        dst = cv2.cvtColor(out, cv2.COLOR_BGR2GRAY).astype(np.float32)

        def ratio(y0, y1, x0, x1):
            return (float(np.var(dst[y0:y1, x0:x1])) /
                    max(float(np.var(src[y0:y1, x0:x1])), 1e-6))

        center = ratio(60, 100, 100, 140)
        corner = ratio(0, 40, 0, 40)
        self.assertGreater(center, corner)
        self.assertGreater(center, 1.0)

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
        self.assertGreaterEqual(record_new.SETTINGS_VERSION, 12)

    def test_hd_preset_is_sharper_default(self):
        hd = record_new.FILTER_PRESETS["hd"]
        self.assertEqual(hd["pc_denoise"], 15)
        self.assertEqual(hd["pc_clarity"], 25)
        self.assertEqual(hd["pc_sharpen"], 80)
        self.assertEqual(hd["pc_bright"], 8)
        self.assertEqual(hd["pc_gamma"], 90)
        self.assertEqual(record_new.PC_DEFAULTS["pc_denoise"], 15)
        self.assertEqual(record_new.PC_DEFAULTS["pc_clarity"], 25)
        self.assertEqual(record_new.PC_DEFAULTS["pc_sharpen"], 80)
        self.assertEqual(record_new.PC_DEFAULTS["pc_bright"], 8)
        self.assertEqual(record_new.PC_DEFAULTS["pc_gamma"], 90)
        self.assertEqual(record_new.DEFAULT_FILTER_MODE, "hd")

    def test_default_crop_is_middle_strip_180_to_420(self):
        self.assertEqual(record_new.DEFAULTS["crop_left"], 0)
        self.assertEqual(record_new.DEFAULTS["crop_right"], 1279)
        self.assertEqual(record_new.DEFAULTS["crop_bottom"], 180)
        self.assertEqual(record_new.DEFAULTS["crop_top"], 420)
        self.assertEqual(record_new._default_crop_for_dims(1280, 720),
                         (0, 1279, 180, 420))
        self.assertEqual(record_new._default_crop_for_dims(1024, 768),
                         (0, 1023, 180, 420))
        self.assertEqual(record_new._default_crop_for_dims(640, 480),
                         (0, 639, 180, 420))
        # Resolution lower than Top=420 cannot contain the strip -> full frame.
        self.assertEqual(record_new._default_crop_for_dims(480, 320),
                         (0, 479, 0, 319))


class SettingsMigrationTests(unittest.TestCase):
    def test_v9_keeps_user_settings_and_upgrades_night(self):
        old = {
            "version": 9,
            "sensor": {"night": 0, "crop_right": 1279, "crop_top": 640,
                       "crop_bottom": 240, "quality": 10},
            "view_rotate": 180,
            "filter": "custom",
        }
        out = record_new._migrate_settings(old)
        self.assertEqual(out["version"], record_new.SETTINGS_VERSION)
        self.assertEqual(out["sensor"]["night"], 1)
        # User crop/rotation/filter must survive the migration.
        self.assertEqual(out["sensor"]["crop_top"], 640)
        self.assertEqual(out["sensor"]["crop_bottom"], 240)
        self.assertEqual(out["sensor"]["quality"], 10)
        self.assertEqual(out["view_rotate"], 180)
        self.assertEqual(out["filter"], "custom")
        self.assertEqual(old["sensor"]["night"], 0)  # input not mutated

    def test_v9_explicit_nonzero_night_kept(self):
        out = record_new._migrate_settings(
            {"version": 9, "sensor": {"night": 3}})
        self.assertEqual(out["sensor"]["night"], 3)

    def test_v10_legacy_hd_custom_gets_new_defaults_keeps_rest(self):
        old = {
            "version": 10,
            "sensor": {"night": 1, "framesize": 12, "aec": 0,
                       "crop_right": 1023, "crop_top": 767},
            "view_rotate": 180,
            "filter": "custom",
            "pc": {"pc_bright": -1, "pc_contrast": 100, "pc_gamma": 100,
                   "pc_clarity": 20, "pc_sharpen": 55, "pc_denoise": 10,
                   "pc_crop": 0, "pc_clahe": 0},
        }
        out = record_new._migrate_settings(old)
        self.assertEqual(out["version"], record_new.SETTINGS_VERSION)
        self.assertEqual(out["pc"]["pc_denoise"], 15)
        self.assertEqual(out["pc"]["pc_clarity"], 25)
        self.assertEqual(out["pc"]["pc_sharpen"], 80)
        self.assertEqual(out["pc"]["pc_bright"], 8)
        self.assertEqual(out["pc"]["pc_gamma"], 90)
        # Other saved preferences and raw sensor settings are preserved.
        self.assertEqual(out["filter"], "custom")
        self.assertEqual(out["view_rotate"], 180)
        self.assertEqual(out["sensor"]["framesize"], 12)
        # Old full-frame default crop -> new default strip for XGA width.
        self.assertEqual(out["sensor"]["crop_top"], 420)
        self.assertEqual(out["sensor"]["crop_bottom"], 180)
        self.assertEqual(out["sensor"]["crop_right"], 1023)
        # Input not mutated, including nested dicts.
        self.assertEqual(old["pc"]["pc_sharpen"], 55)
        self.assertEqual(old["pc"]["pc_bright"], -1)
        self.assertEqual(old["sensor"]["crop_top"], 767)
        self.assertEqual(old["version"], 10)

    def test_v10_hd_and_sharpen_presets_upgraded(self):
        for flt, expected in (("hd", (15, 25, 80)),
                              ("sharpen", (20, 25, 100))):
            old = {
                "version": 10,
                "filter": flt,
                "sensor": {"night": 0},
                "pc": {"pc_bright": 0, "pc_denoise": 10 if flt == "hd" else 20,
                       "pc_clarity": 20 if flt == "hd" else 25,
                       "pc_sharpen": 55 if flt == "hd" else 70},
            }
            out = record_new._migrate_settings(old)
            self.assertEqual(
                (out["pc"]["pc_denoise"], out["pc"]["pc_clarity"],
                 out["pc"]["pc_sharpen"]), expected)
            if flt == "hd":
                self.assertEqual(out["pc"]["pc_bright"], 8)
                self.assertEqual(out["pc"]["pc_gamma"], 90)
            else:
                self.assertEqual(out["pc"]["pc_bright"], 0)
                self.assertEqual(out["pc"].get("pc_gamma", 100), 100)
            # night=0 chosen after v10 default became 1 must be kept.
            self.assertEqual(out["sensor"]["night"], 0)
            # Missing crop = legacy all-zero full frame -> new HD strip.
            self.assertEqual(out["sensor"]["crop_bottom"], 180)
            self.assertEqual(out["sensor"]["crop_top"], 420)

    def test_v11_full_crop_and_hd_custom_get_new_defaults(self):
        old = {
            "version": 11,
            "sensor": {"framesize": 12, "crop_left": 0, "crop_right": 1023,
                       "crop_bottom": 0, "crop_top": 767},
            "view_rotate": 180,
            "filter": "custom",
            "pc": {"pc_bright": -1, "pc_gamma": 100, "pc_denoise": 15,
                   "pc_clarity": 25, "pc_sharpen": 80, "pc_crop": 0},
        }
        out = record_new._migrate_settings(old)
        self.assertEqual(out["version"], record_new.SETTINGS_VERSION)
        self.assertEqual(out["sensor"]["crop_left"], 0)
        self.assertEqual(out["sensor"]["crop_right"], 1023)
        self.assertEqual(out["sensor"]["crop_bottom"], 180)
        self.assertEqual(out["sensor"]["crop_top"], 420)
        self.assertEqual(out["pc"]["pc_bright"], 8)
        self.assertEqual(out["pc"]["pc_gamma"], 90)
        self.assertEqual(out["pc"]["pc_clarity"], 25)
        self.assertEqual(out["pc"]["pc_sharpen"], 80)
        self.assertEqual(out["view_rotate"], 180)
        self.assertEqual(old["sensor"]["crop_top"], 767)  # input untouched

    def test_v11_custom_crop_and_brightness_preserved(self):
        old = {
            "version": 11,
            "sensor": {"framesize": 13, "crop_left": 0, "crop_right": 1279,
                       "crop_bottom": 100, "crop_top": 640},
            "filter": "custom",
            "pc": {"pc_bright": -3, "pc_gamma": 95, "pc_denoise": 15,
                   "pc_clarity": 25, "pc_sharpen": 80},
        }
        out = record_new._migrate_settings(old)
        self.assertEqual((out["sensor"]["crop_left"],
                          out["sensor"]["crop_right"],
                          out["sensor"]["crop_bottom"],
                          out["sensor"]["crop_top"]),
                         (0, 1279, 100, 640))
        self.assertEqual(out["pc"]["pc_bright"], -3)
        self.assertEqual(out["pc"]["pc_gamma"], 95)

    def test_v11_hd_preset_gets_new_brightness_keeps_pc_crop(self):
        old = {
            "version": 11,
            "filter": "hd",
            "sensor": {"framesize": 13, "crop_left": 0, "crop_right": 1279,
                       "crop_bottom": 0, "crop_top": 719},
            "pc": {"pc_bright": 0, "pc_contrast": 100, "pc_gamma": 100,
                   "pc_denoise": 15, "pc_clarity": 25, "pc_sharpen": 80,
                   "pc_crop": 7, "pc_clahe": 0},
        }
        out = record_new._migrate_settings(old)
        self.assertEqual(out["pc"]["pc_bright"], 8)
        self.assertEqual(out["pc"]["pc_gamma"], 90)
        self.assertEqual(out["pc"]["pc_crop"], 7)
        self.assertEqual(out["sensor"]["crop_bottom"], 180)
        self.assertEqual(out["sensor"]["crop_top"], 420)

    def test_v11_intermediate_strip_320_480_upgraded_to_180_420(self):
        old = {
            "version": 11,
            "filter": "hd",
            "sensor": {"framesize": 12, "crop_left": 0, "crop_right": 1023,
                       "crop_bottom": 320, "crop_top": 480},
            "view_rotate": 180,
            "pc": {"pc_bright": 0, "pc_gamma": 100, "pc_denoise": 15,
                   "pc_clarity": 25, "pc_sharpen": 80},
        }
        out = record_new._migrate_settings(old)
        self.assertEqual((out["sensor"]["crop_left"],
                          out["sensor"]["crop_right"],
                          out["sensor"]["crop_bottom"],
                          out["sensor"]["crop_top"]),
                         (0, 1023, 180, 420))
        self.assertEqual(out["pc"]["pc_bright"], 8)
        self.assertEqual(out["pc"]["pc_gamma"], 90)
        self.assertEqual(out["view_rotate"], 180)
        self.assertEqual(old["sensor"]["crop_bottom"], 320)  # input untouched

    def test_v10_other_custom_filter_untouched(self):
        old = {
            "version": 10,
            "filter": "custom",
            "pc": {"pc_denoise": 40, "pc_clarity": 15, "pc_sharpen": 30},
        }
        out = record_new._migrate_settings(old)
        self.assertEqual(out["version"], record_new.SETTINGS_VERSION)
        self.assertEqual(out["pc"]["pc_denoise"], 40)
        self.assertEqual(out["pc"]["pc_clarity"], 15)
        self.assertEqual(out["pc"]["pc_sharpen"], 30)

    def test_current_version_is_not_mutated(self):
        data = {"version": record_new.SETTINGS_VERSION,
                "sensor": {"night": 0}}
        out = record_new._migrate_settings(data)
        self.assertIs(out, data)
        self.assertEqual(out["sensor"]["night"], 0)

    def test_old_or_invalid_settings_rejected(self):
        self.assertIsNone(record_new._migrate_settings({"version": 8}))
        self.assertIsNone(record_new._migrate_settings(None))
        self.assertIsNone(record_new._migrate_settings({"version": "x"}))


class TemporalDenoiseTests(unittest.TestCase):
    def test_temporal_denoise_reduces_static_noise(self):
        if not _REAL_CV2:
            return
        rng = np.random.default_rng(1)
        base = np.full((48, 48, 3), 100, dtype=np.uint8)
        params = {"pc_denoise": 20}
        frames = [
            np.clip(base.astype(np.int16) + rng.normal(0, 8, base.shape),
                    0, 255).astype(np.uint8)
            for _ in range(8)
        ]
        state = {}
        outs = [record_new.apply_pc_image(f, params, temporal=state)
                for f in frames]
        single = record_new.apply_pc_image(frames[-1], params)
        g_out = cv2.cvtColor(outs[-1], cv2.COLOR_BGR2GRAY).astype(np.float32)
        g_one = cv2.cvtColor(single, cv2.COLOR_BGR2GRAY).astype(np.float32)
        self.assertLess(float(g_out.std()), float(g_one.std()) * 0.9)

    def test_temporal_denoise_does_not_ghost_motion(self):
        if not _REAL_CV2:
            return
        params = {"pc_denoise": 20}
        a = np.full((64, 64, 3), 60, dtype=np.uint8)
        b = a.copy()
        b[20:44, 20:44] = 200
        state = {}
        record_new.apply_pc_image(a, params, temporal=state)
        out = record_new.apply_pc_image(b, params, temporal=state)
        self.assertGreater(int(out[32, 32, 0]), 150)
        self.assertLess(int(out[5, 5, 0]), 90)

    def test_temporal_state_cleared_when_denoise_off(self):
        if not _REAL_CV2:
            return
        frame = np.full((32, 32, 3), 100, dtype=np.uint8)
        state = {"y": frame[:, :, 0].copy(), "cr": frame[:, :, 0].copy(),
                 "cb": frame[:, :, 0].copy(), "t": time.monotonic()}
        record_new.apply_pc_image(frame, {"pc_denoise": 0}, temporal=state)
        self.assertEqual(state, {})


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


class FirmwareApplyRegressionTests(unittest.TestCase):
    """Firmware apply path must not swallow configs or skip manual values."""

    def setUp(self):
        self.src = open(os.path.join(ROOT, "src", "esp_video_capture.c"),
                        encoding="utf-8").read()

    def test_firmware_boot_default_crop_matches_python(self):
        self.assertIn(".crop_right   = 1279,", self.src)
        self.assertIn(".crop_top     = 420,", self.src)
        self.assertIn(".crop_bottom  = 180,", self.src)

    def test_manual_aec_agc_rewritten_on_auto_to_manual_switch(self):
        # Auto AEC/AGC overwrite sensor exposure/gain registers while
        # _applied_cfg still holds the configured manual values. Switching
        # back to manual must write those values even if they did not change.
        self.assertIn(
            "if (!c->aec && (CFG_CHANGED(aec) || CFG_CHANGED(aec_value)))",
            self.src)
        self.assertIn(
            "if (!c->agc && (CFG_CHANGED(agc) || CFG_CHANGED(agc_gain)))",
            self.src)

    def test_camera_init_consumes_pending_config_atomically(self):
        # A CFG arriving during esp_camera_init()/1500 ms settle delay must not
        # be overwritten by an older snapshot and then cleared as dirty.
        self.assertIn(
            "if (!camera_config_take_pending(&cfg))\n"
            "            camera_config_get(&cfg);",
            self.src)
        self.assertNotIn("camera_apply_cfg(s, &cfg, geometry_done);\n"
                         "        camera_config_take_pending(&cfg);",
                         self.src)

    def test_manual_aec_disables_night_extra_lines_and_dummy_frames(self):
        # night=1 leaves auto-frame-rate extra lines (EXL) and dummy frames;
        # with manual exposure (aec=0) EXL is never auto-cleared, so aec_value
        # is silently extended (791 + 1248 lines) and FPS gets stuck ~3.3
        # regardless of crop/JPEG size. Manual AEC must force fixed timing.
        self.assertIn("if (!aec_auto)\n        night = 0;", self.src)
        self.assertIn(
            "CFG_CHANGED(clkdiv) || CFG_CHANGED(night) || CFG_CHANGED(aec)",
            self.src)
        self.assertIn(
            "ov2640_apply_timing(s, c->clkdiv, c->night, c->aec != 0);",
            self.src)
        self.assertIn(".night        = 1,", self.src)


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
