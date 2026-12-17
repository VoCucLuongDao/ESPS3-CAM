import types
import unittest
from unittest import mock

import numpy as np

# Headless environments may not ship Tk/CV2; keep the image-pipeline tests runnable.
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


def _frame():
    return np.full((80, 120, 3), 128, dtype=np.uint8)


class ApplyPcImageTests(unittest.TestCase):
    def test_neutral_returns_unchanged(self):
        frame = _frame()
        result = record_new.apply_pc_image(frame, {})
        self.assertEqual(result.shape, frame.shape)
        self.assertEqual(result.dtype, frame.dtype)
        self.assertTrue(np.array_equal(result, frame))

    def test_crop_removes_edges(self):
        frame = np.arange(80 * 120 * 3, dtype=np.uint8).reshape(80, 120, 3)
        result = record_new.apply_pc_image(frame, {"pc_crop": 20})
        # pc_crop=20 cuts 10% of min(h,w)=80 => 8 px from every edge:
        # height 80-16=64, width 120-16=104.
        self.assertEqual(result.shape, (64, 104, 3))

    def test_clamps_invalid_parameters(self):
        frame = _frame()
        result = record_new.apply_pc_image(
            frame,
            {
                "pc_bright": 999,
                "pc_contrast": -999,
                "pc_denoise": 999,
                "pc_clarity": -50,
                "pc_sharpen": -50,
            },
        )
        self.assertEqual(result.shape, frame.shape)

    def test_returns_original_on_opencv_error(self):
        frame = _frame()

        def fail(*_args, **_kwargs):
            raise record_new.cv2.error("boom")

        with mock.patch.object(record_new.cv2, "GaussianBlur", fail):
            result = record_new.apply_pc_image(frame, {"pc_denoise": 40})
        self.assertTrue(np.array_equal(result, frame))


class DisplayGeometryTests(unittest.TestCase):
    def test_framesize_dims(self):
        self.assertEqual(record_new._framesize_dims({"framesize": 13}),
                         (1280, 720))
        self.assertEqual(record_new._framesize_dims({"framesize": 12}),
                         (1024, 768))
        self.assertEqual(record_new._framesize_dims({}), (1280, 720))

    def test_sensor_crop_window_full_matches_driver_presets(self):
        cases = [
            # fs, (out_w, out_h), (win_w, win_h), (off_x, off_y), mode
            (13, (1280, 720), (1600, 900), (0, 150), 0),
            (12, (1024, 768), (1600, 1200), (0, 0), 0),
            (11, (800, 600), (800, 600), (0, 0), 1),
            (10, (640, 480), (800, 600), (0, 0), 1),
            (6, (320, 240), (400, 296), (0, 0), 2),
            (1, (160, 120), (400, 296), (0, 0), 2),
        ]
        for fs, out_wh, win_wh, off_xy, mode in cases:
            g = record_new.sensor_crop_window(fs, 0, out_wh[0] - 1,
                                              0, out_wh[1] - 1)
            self.assertTrue(g["full"], fs)
            self.assertEqual((g["out_w"], g["out_h"]), out_wh, fs)
            self.assertEqual((g["win_w"], g["win_h"]), win_wh, fs)
            self.assertEqual((g["off_x"], g["off_y"]), off_xy, fs)
            self.assertEqual(g["mode"], mode, fs)

    def test_sensor_crop_window_quantized_and_bounded(self):
        # HD crop 400x300 centered: JPEG OV2640 chỉ xuất block 16x8 nên
        # output 400x296 (height làm tròn xuống bội 8); cửa sổ sensor theo
        # tỉ lệ 1600/1280 = 1.25 (500x370 -> 372 do lượng tử 4 px).
        g = record_new.sensor_crop_window(13, 100, 499, 100, 399)
        self.assertFalse(g["full"])
        self.assertEqual((g["out_w"], g["out_h"]), (400, 296))
        self.assertEqual((g["win_w"], g["win_h"]), (500, 372))
        self.assertEqual((g["off_x"], g["off_y"]), (125, 552))
        self.assertEqual(g["out_w"] % 16, 0)
        self.assertEqual(g["out_h"] % 8, 0)
        for v in (g["win_w"], g["win_h"]):
            self.assertEqual(v % 4, 0)
        self.assertGreaterEqual(g["win_w"], g["out_w"])
        self.assertGreaterEqual(g["win_h"], g["out_h"])
        self.assertGreaterEqual(g["off_x"], 0)
        self.assertGreaterEqual(g["off_y"], 150)
        self.assertLessEqual(g["off_x"] + g["win_w"], 1600)
        self.assertLessEqual(g["off_y"] + g["win_h"], 150 + 900)

        # Width/height không chia hết 16x8 được làm tròn xuống đúng block JPEG.
        g2 = record_new.sensor_crop_window(13, 540, 739, 308, 411)
        self.assertEqual((g2["out_w"], g2["out_h"]), (192, 104))
        self.assertEqual((g2["win_w"], g2["win_h"]), (240, 132))
        self.assertEqual((g2["off_x"], g2["off_y"]), (680, 534))

        # Edge quadrants stay inside the 16:9 base window.
        top_right = record_new.sensor_crop_window(13, 640, 1279, 360, 719)
        self.assertEqual((top_right["out_w"], top_right["out_h"]),
                         (640, 360))
        self.assertEqual((top_right["win_w"], top_right["win_h"]),
                         (800, 452))
        self.assertEqual((top_right["off_x"], top_right["off_y"]),
                         (800, 150))
        bottom_left = record_new.sensor_crop_window(13, 0, 639, 0, 359)
        self.assertEqual((bottom_left["out_w"], bottom_left["out_h"]),
                         (640, 360))
        self.assertEqual((bottom_left["win_w"], bottom_left["win_h"]),
                         (800, 452))
        self.assertEqual((bottom_left["off_x"], bottom_left["off_y"]),
                         (0, 598))

        # Tiny crop is raised to the 96x96 minimum (dưới ngưỡng này OV2640
        # không trả frame JPEG ổn định) và cửa sổ sensor tương ứng 120x120.
        tiny = record_new.sensor_crop_window(13, 10, 11, 10, 11)
        self.assertEqual((tiny["out_w"], tiny["out_h"]), (96, 96))
        self.assertEqual((tiny["win_w"], tiny["win_h"]), (120, 120))
        self.assertGreaterEqual(tiny["win_w"], tiny["out_w"])
        self.assertGreaterEqual(tiny["win_h"], tiny["out_h"])
        self.assertEqual(tiny["out_w"] % 16, 0)
        self.assertEqual(tiny["out_h"] % 8, 0)

        # Invalid/out-of-range pairs are sanitized like cam_config_sanitize():
        # 500/400 -> Left=399, 10/10 -> Bottom=9, Top=10; tiny result raised
        # to 96x96 centered on the sanitized crop (window clamped to base).
        inv = record_new.sensor_crop_window(13, 500, 400, 10, 10)
        self.assertFalse(inv["full"])
        self.assertEqual((inv["out_w"], inv["out_h"]), (96, 96))
        self.assertEqual((inv["win_w"], inv["win_h"]), (120, 120))
        self.assertEqual((inv["off_x"], inv["off_y"]), (440, 930))
        self.assertEqual(record_new._sanitize_crop(1280, 720, 500, 400,
                                                   10, 10),
                         (399, 400, 9, 10))
        # Right=0/Top=0 with Left/Bottom >= it keeps 0 < 1.
        self.assertEqual(record_new._sanitize_crop(1280, 720, 1279, 0,
                                                   719, 0),
                         (0, 1, 0, 1))
        # Out-of-range values clamp to width-1/height-1 (full frame).
        self.assertEqual(record_new._sanitize_crop(1280, 720, 0, 2000,
                                                   0, 2000),
                         (0, 1279, 0, 719))

        # All-zero legacy request is full frame (firmware compatibility).
        zero = record_new.sensor_crop_window(13, 0, 0, 0, 0)
        self.assertTrue(zero["full"])
        self.assertEqual((zero["out_w"], zero["out_h"]), (1280, 720))

    def test_display_uses_firmware_cropped_frame_without_recropping(self):
        params = dict(record_new.DEFAULTS)
        params.update(framesize=13, crop_left=0, crop_right=1279,
                      crop_bottom=0, crop_top=719)
        frame = np.full((720, 1280, 3), 200, dtype=np.uint8)
        out = record_new.prepare_display_frame(frame, params, 0, True)
        self.assertEqual(out.shape, (720, 1280, 3))
        if not _REAL_CV2:
            return
        self.assertTrue(np.array_equal(out, frame))

    def test_crop_contain_and_rotation(self):
        if not _REAL_CV2:
            return
        # Firmware already cropped to 400x300; keep old crop bounds in params
        # to prove PC does NOT crop a second time.
        params = dict(record_new.DEFAULTS)
        params.update(framesize=13, crop_left=100, crop_right=499,
                      crop_bottom=100, crop_top=399)
        cropped = np.full((300, 400, 3), 200, dtype=np.uint8)
        out = record_new.prepare_display_frame(cropped, params, 0, True)
        self.assertEqual(out.shape, (720, 1280, 3))
        # contain scale = min(1280/400, 720/300) = 2.4 => 960x720 centered.
        nz = np.argwhere(out.max(axis=2) > 0)
        self.assertEqual(nz[:, 0].min(), 0)
        self.assertEqual(nz[:, 0].max(), 719)
        self.assertEqual(nz[:, 1].min(), 160)
        self.assertEqual(nz[:, 1].max(), 1119)

        # Rotate 90 deg CW: 400x300 -> 300x400, scale 1.8 => 540x720.
        out90 = record_new.prepare_display_frame(cropped, params, 90, True)
        self.assertEqual(out90.shape, (720, 1280, 3))
        nz90 = np.argwhere(out90.max(axis=2) > 0)
        self.assertEqual(nz90[:, 0].min(), 0)
        self.assertEqual(nz90[:, 0].max(), 719)
        self.assertEqual(nz90[:, 1].min(), 370)
        self.assertEqual(nz90[:, 1].max(), 909)

        # A full frame sent with stale/invalid crop params stays full frame:
        # PC must not apply crop itself anymore.
        full = np.full((720, 1280, 3), 200, dtype=np.uint8)
        invalid = dict(params, crop_left=500, crop_right=400,
                       crop_bottom=0, crop_top=0)
        out_full = record_new.prepare_display_frame(full, invalid, 0, True)
        self.assertTrue(np.array_equal(out_full, full))


if __name__ == "__main__":
    unittest.main()
