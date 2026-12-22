# Hardware verify: mimic record_new.py listeners, do NOT use its GUI.
# UDP 5559 discovery reply, TCP 1557 video (auth + frames), TCP 1558 control.
import socket, struct, threading, time

UDP_PORT = 5559
VIDEO_PORT = 1557
CTRL_PORT = 1558
PASS = b"pass187631\n"

log = lambda *a: print(f"[{time.strftime('%H:%M:%S')}]", *a, flush=True)

stats = {"frames": 0, "bytes": 0, "bad": 0, "dims": set()}
stop = False
ctrl_sock = [None]
ctrl_lock = threading.Lock()

def local_ip_for(peer):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(peer); return s.getsockname()[0]
    except OSError:
        return "192.168.1.100"
    finally:
        s.close()

def udp_discovery():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.bind(("0.0.0.0", UDP_PORT))
    sock.settimeout(1.0)
    log("UDP discovery :5559 listening")
    while not stop:
        try:
            data, addr = sock.recvfrom(1024)
        except socket.timeout:
            continue
        except OSError:
            break
        if data.startswith(b"DISCOVER_SERVER"):
            ip = local_ip_for(addr)
            try:
                sock.sendto(f"KEY-IP {ip}".encode(), addr)
                log(f"UDP: DISCOVER from {addr[0]} -> KEY-IP {ip}")
            except OSError as e:
                log("UDP reply fail", e)
        elif data.startswith(b"ESP32 "):
            log("UDP announce:", data.decode(errors="ignore").strip())
    sock.close()

def video_server():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", VIDEO_PORT))
    srv.listen(1)
    srv.settimeout(1.0)
    log(f"Video server :{VIDEO_PORT} waiting...")
    while not stop:
        try:
            conn, addr = srv.accept()
        except socket.timeout:
            continue
        except OSError:
            break
        log(f"Video connection from {addr}")
        conn.settimeout(10)
        conn.sendall(PASS)
        buf = b""
        try:
            while b"\n" not in buf:
                chunk = conn.recv(128)
                if not chunk: raise ConnectionError("auth closed")
                buf += chunk
            if b"AUTH_OK" not in buf:
                log("AUTH FAIL, got:", buf[:80]); conn.close(); continue
            log("AUTH_OK; streaming frames")
            carry = bytearray(buf[buf.find(b"\n")+1:])
            conn.settimeout(None)
            while not stop:
                while len(carry) < 4:
                    c = conn.recv(65536)
                    if not c: raise ConnectionError("eof hdr")
                    carry += c
                size = struct.unpack("<I", carry[:4])[0]
                del carry[:4]
                if size == 0 or size > 2_000_000:
                    log("bad frame size", size); break
                while len(carry) < size:
                    c = conn.recv(min(262144, size - len(carry)))
                    if not c: raise ConnectionError("eof payload")
                    carry += c
                payload = bytes(carry[:size]); del carry[:size]
                jpeg = payload[4:] if len(payload) > 4 and payload[:2] != b"\xff\xd8" else payload
                stats["frames"] += 1
                stats["bytes"] += len(jpeg)
                if jpeg[:2] == b"\xff\xd8" and jpeg[-2:] == b"\xff\xd9":
                    i = 2
                    while i + 9 < len(jpeg):
                        if jpeg[i] != 0xFF: i += 1; continue
                        m = jpeg[i+1]
                        if m in (0xC0, 0xC1, 0xC2):
                            h = struct.unpack(">H", jpeg[i+5:i+7])[0]
                            w = struct.unpack(">H", jpeg[i+7:i+9])[0]
                            stats["dims"].add((w, h)); break
                        elif m in (0xD8, 0xD9) or 0xD0 <= m <= 0xD7:
                            i += 2
                        else:
                            ln = struct.unpack(">H", jpeg[i+2:i+4])[0]
                            i += 2 + ln
                else:
                    stats["bad"] += 1
        except (ConnectionError, OSError) as e:
            log("video session end:", e)
        finally:
            try: conn.close()
            except OSError: pass
    srv.close()

def ctrl_server():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", CTRL_PORT))
    srv.listen(1)
    srv.settimeout(1.0)
    log(f"Control server :{CTRL_PORT} waiting...")
    while not stop:
        try:
            conn, addr = srv.accept()
        except socket.timeout:
            continue
        except OSError:
            break
        log(f"Control connection from {addr}")
        conn.settimeout(10)
        try:
            buf = b""
            while b"\n" not in buf:
                c = conn.recv(256)
                if not c: raise ConnectionError("ctrl eof")
                buf += c
            log("ctrl hello:", buf.split(b"\n")[0])
            ctrl_buf[0] = buf[buf.find(b"\n")+1:] if b"\n" in buf else b""
            with ctrl_lock:
                ctrl_sock[0] = conn
            conn.settimeout(None)
            # KHÔNG recv nữa: main thread gửi lệnh/đọc reply. Dòng async
            # (EVT...) sẽ được stat_window/send_cfg đọc và bỏ qua.
        except (ConnectionError, OSError) as e:
            log("ctrl hello fail:", e)
            try: conn.close()
            except OSError: pass
    srv.close()

ctrl_buf = [b""]

def _read_ctrl_line(timeout=5):
    """Đọc 1 dòng reply từ ctrl socket (bỏ qua dòng async như EVT)."""
    conn = ctrl_sock[0]
    conn.settimeout(timeout)
    data = ctrl_buf[0]
    try:
        while b"\n" not in data:
            c = conn.recv(4096)
            if not c:
                conn.settimeout(None); return None
            data += c
    except socket.timeout:
        conn.settimeout(None); return None
    conn.settimeout(None)
    nl = data.find(b"\n")
    ctrl_buf[0] = data[nl+1:]
    return data[:nl].decode(errors="ignore").strip()

def stat_window():
    with ctrl_lock:
        conn = ctrl_sock[0]
        if conn is None: log("no ctrl conn"); return None
        conn.sendall(b"STAT\n")
    # đọc tới khi gặp dòng STAT (bỏ EVT/OK lẻ)
    for _ in range(6):
        line = _read_ctrl_line(6)
        if line is None: log("STAT timeout"); return None
        if line.startswith("STAT"): return line
        log("  (skip async:", line, ")")
    return None

def send_cfg(cfg):
    with ctrl_lock:
        conn = ctrl_sock[0]
        if conn is None: log("no ctrl conn for CFG"); return
        conn.sendall(("CFG " + cfg + "\n").encode())
    for _ in range(6):
        line = _read_ctrl_line(6)
        if line is None: log("CFG reply timeout"); return
        log("CFG reply:", line)
        if line in ("OK",) or line.startswith("ERR") or line.startswith("OK "):
            return
        log("  (skip async:", line, ")")

def frame_window(seconds):
    f0, b0 = stats["frames"], stats["bytes"]
    dims0 = set(stats["dims"])
    t0 = time.time()
    time.sleep(seconds)
    dt = time.time() - t0
    f1, b1 = stats["frames"], stats["bytes"]
    fps = (f1 - f0) / dt
    kbps = (b1 - b0) * 8 / dt / 1000
    log(f"frames: {f1-f0} in {dt:.1f}s -> fps={fps:.1f}, {kbps:.0f} kbit/s, "
        f"dims={sorted(stats['dims'])}, bad={stats['bad']}")

def main():
    global stop
    threading.Thread(target=udp_discovery, daemon=True).start()
    threading.Thread(target=video_server, daemon=True).start()
    threading.Thread(target=ctrl_server, daemon=True).start()

    log("waiting for ESP32 video+ctrl connections (max 120s)...")
    t0 = time.time()
    while time.time() - t0 < 120:
        if stats["frames"] > 0 and ctrl_sock[0] is not None:
            break
        time.sleep(1)
    if stats["frames"] == 0 or ctrl_sock[0] is None:
        log("NO CONNECTION after 120s — abort"); stop=True; return

    log("=== BASELINE (full frame) ===")
    s = stat_window(); log("STAT:", s)
    frame_window(8)

    log("=== APPLY CROP left=320 right=960 bottom=180 top=540 (expect ~640x360) ===")
    send_cfg("crop_left=320 crop_right=960 crop_bottom=180 crop_top=540")
    time.sleep(5)
    s = stat_window(); log("STAT:", s)
    frame_window(8)

    log("=== CROP left=200 right=1080 bottom=100 top=620 ===")
    send_cfg("crop_left=200 crop_right=1080 crop_bottom=100 crop_top=620")
    time.sleep(5)
    s = stat_window(); log("STAT:", s)
    frame_window(8)

    log("=== RESTORE FULL ===")
    send_cfg("crop_left=0 crop_right=1279 crop_bottom=0 crop_top=719")
    time.sleep(5)
    s = stat_window(); log("STAT:", s)
    frame_window(8)

    stop = True
    log("done")

if __name__ == "__main__":
    main()
