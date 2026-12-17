import socket
import struct
import threading
import time
import sys
import types

stub = types.ModuleType("tkinter")
class _Dummy:
    def __init__(self, *args, **kwargs): pass
ttk = types.ModuleType("tkinter.ttk")
for name in ("Frame", "Label", "Combobox", "Entry", "Scale", "Checkbutton", "Button", "Separator", "Notebook", "Canvas", "Scrollbar"):
    setattr(stub, name, _Dummy)
    setattr(ttk, name, _Dummy)
stub.ttk = ttk
stub.Tk = _Dummy
sys.modules["tkinter"] = stub
sys.modules["tkinter.ttk"] = ttk
for name in ("cv2", "numpy"):
    sys.modules.setdefault(name, types.ModuleType(name))

import record_new as r

HOST_IP = "192.168.1.213"
video_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
video_srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
video_srv.bind(("0.0.0.0", r.SERVER_PORT))
video_srv.listen(1)
video_srv.settimeout(1)
ctrl_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
ctrl_srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
ctrl_srv.bind(("0.0.0.0", r.CONTROL_PORT))
ctrl_srv.listen(1)
ctrl_srv.settimeout(1)
udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
udp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
udp.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
udp.bind(("0.0.0.0", r.UDP_BROADCAST_PORT))
udp.settimeout(0.5)

def udp_loop():
    while True:
        try:
            data, addr = udp.recvfrom(1024)
        except socket.timeout:
            continue
        if data.startswith(b"DISCOVER_SERVER"):
            udp.sendto(b"KEY-IP " + HOST_IP.encode(), addr)
            print("[HOST] discovery reply ->", addr, flush=True)
threading.Thread(target=udp_loop, daemon=True).start()
def announce_loop():
    while True:
        try:
            udp.sendto(b"KEY-IP " + HOST_IP.encode(), ("255.255.255.255", r.UDP_BROADCAST_PORT))
        except OSError:
            pass
        time.sleep(2)
threading.Thread(target=announce_loop, daemon=True).start()

stats = {"frames": 0, "bytes": 0, "bad": 0, "connected": False, "last": 0.0, "last_len": 0}
lock = threading.Lock()
def video_loop():
    while True:
        try:
            conn, addr = video_srv.accept()
        except socket.timeout:
            continue
        conn.settimeout(15)
        conn.sendall(b"pass187631\n")
        auth = conn.recv(64)
        if b"AUTH_OK" not in auth:
            conn.close(); continue
        print("[HOST] video", addr, flush=True)
        with lock:
            stats["connected"] = True
        reader = r._StreamReader(conn, b"")
        try:
            while True:
                h = reader.read(4)
                if h is None: break
                size = struct.unpack("<I", h)[0]
                payload = reader.read(size)
                if payload is None: break
                now = time.time()
                good = len(payload) >= 4 and payload[:2] == b"\xff\xd8" and payload[-2:] == b"\xff\xd9"
                with lock:
                    if good:
                        dt = now - stats["last"] if stats["last"] else 0
                        stats["frames"] += 1
                        stats["bytes"] += len(payload)
                        stats["last"] = now
                        stats["last_len"] = len(payload)
                        if stats["frames"] % 10 == 0 or stats["frames"] <= 3:
                            open('.tmp_live_latest.jpg', 'wb').write(payload)
                        if stats["frames"] <= 3 or stats["frames"] % 10 == 0:
                            print(f"[HOST] frame#{stats['frames']} len={len(payload)} dt={dt:.2f}s", flush=True)
                    else:
                        stats["bad"] += 1
        except Exception as exc:
            print("[HOST] video error", exc, flush=True)
        finally:
            conn.close()
            with lock:
                stats["connected"] = False
            print("[HOST] video disconnected", flush=True)
threading.Thread(target=video_loop, daemon=True).start()

ctrl_conn = None
def ctrl_loop():
    global ctrl_conn
    while True:
        try:
            conn, addr = ctrl_srv.accept()
        except socket.timeout:
            continue
        print("[HOST] ctrl", addr, flush=True)
        ctrl_conn = conn
        conn.settimeout(1)
        buf = b""
        try:
            while True:
                try:
                    chunk = conn.recv(512)
                except socket.timeout:
                    continue
                if not chunk: break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode(errors="ignore").strip()
                    if text:
                        print("[CTRL]", text, flush=True)
        except Exception as exc:
            print("[HOST] ctrl error", exc, flush=True)
        finally:
            conn.close()
threading.Thread(target=ctrl_loop, daemon=True).start()

print("[HOST] ready", flush=True)
t0 = time.time()
phase = 0
next_action = None
next_print = t0 + 4
while time.time() - t0 < 55:
    now = time.time()
    if now >= next_print:
        with lock:
            f, b, bad, connected, last_len = stats["frames"], stats["bytes"], stats["bad"], stats["connected"], stats["last_len"]
        print(f"[HOST] t={now-t0:.1f}s connected={connected} frames={f} bytes={b} bad={bad} last={last_len} fps={f/max(now-t0,1e-6):.2f}", flush=True)
        next_print += 5
    if ctrl_conn is not None and next_action is None:
        next_action = now + 8
        print("[HOST] control ready; starting phase", flush=True)
    if now >= (next_action or 1e18) and ctrl_conn is not None:
        try:
            if phase == 0:
                ctrl_conn.sendall(b"STAT\n")
                print("[HOST] -> STAT", flush=True)
                next_action = now + 6
            elif phase == 1:
                ctrl_conn.sendall(b"NET txp=80\n")
                print("[HOST] -> NET txp=80", flush=True)
                next_action = now + 3
            elif phase == 2:
                ctrl_conn.sendall(b"STAT\n")
                print("[HOST] -> STAT", flush=True)
                next_action = now + 6
            elif phase == 3:
                ctrl_conn.sendall(b"CFG quality=22\n")
                print("[HOST] -> CFG quality=22", flush=True)
                next_action = now + 10
            elif phase == 4:
                ctrl_conn.sendall(b"STAT\n")
                print("[HOST] -> STAT", flush=True)
                next_action = now + 10
            elif phase == 5:
                ctrl_conn.sendall(b"CFG quality=16\n")
                print("[HOST] -> CFG quality=16", flush=True)
                next_action = now + 10
            elif phase == 6:
                ctrl_conn.sendall(b"STAT\n")
                print("[HOST] -> STAT", flush=True)
                next_action = now + 99
            else:
                next_action = now + 99
            phase += 1
        except OSError:
            next_action = now + 2
    time.sleep(0.1)
with lock:
    f, b, bad = stats["frames"], stats["bytes"], stats["bad"]
print(f"[HOST] DONE frames={f} bytes={b} bad={bad} avg_fps={f/55:.2f}", flush=True)
