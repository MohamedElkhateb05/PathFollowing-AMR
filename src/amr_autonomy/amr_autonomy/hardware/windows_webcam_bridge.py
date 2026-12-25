"""Zero-framework Windows-to-WSL2 MJPEG webcam bridge (uses only Python stdlib + OpenCV).

Use this when running ROS 2 inside WSL2 and Windows/USBPcap prevents usbipd from attaching
the webcam to /dev/video0.

Run on WINDOWS (PowerShell / Command Prompt):
    pip install opencv-python
    python windows_webcam_bridge.py --index 0 --width 640 --height 480 --port 8080

Then in WSL2:
    WIN_IP=$(ip route show | awk '/default/ {print $3}')
    ros2 launch amr_bringup hardware_calibrate_intrinsics.launch.py \\
        source_type:=video source_path:=http://$WIN_IP:8080/video square_size_m:=0.025
"""
from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import time

import cv2


class SharedFrame:
    def __init__(self):
        self.lock = threading.Lock()
        self.jpeg = None
        self.cond = threading.Condition(self.lock)
        self.running = True


def capture_loop(cap: cv2.VideoCapture, shared: SharedFrame, quality: int):
    encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)]
    while shared.running:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.01)
            continue
        ok, buf = cv2.imencode('.jpg', frame, encode_params)
        if not ok:
            continue
        with shared.cond:
            shared.jpeg = buf.tobytes()
            shared.cond.notify_all()


def make_handler(shared: SharedFrame):
    class MJPEGHandler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):  # noqa: A002
            pass

        def do_GET(self):  # noqa: N802
            if self.path not in ('/', '/video', '/video.mjpg'):
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Age', '0')
            self.send_header('Cache-Control', 'no-cache, private')
            self.send_header('Pragma', 'no-cache')
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
            self.end_headers()
            try:
                while shared.running:
                    with shared.cond:
                        shared.cond.wait(timeout=1.0)
                        data = shared.jpeg
                    if not data:
                        continue
                    self.wfile.write(b'--FRAME\r\n')
                    self.wfile.write(b'Content-Type: image/jpeg\r\n')
                    self.wfile.write(f'Content-Length: {len(data)}\r\n\r\n'.encode('ascii'))
                    self.wfile.write(data)
                    self.wfile.write(b'\r\n')
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

    return MJPEGHandler


def main():
    parser = argparse.ArgumentParser(description='Stream a Windows webcam over HTTP MJPEG to WSL2.')
    parser.add_argument('--index', type=int, default=0, help='Windows camera index (default: 0)')
    parser.add_argument('--width', type=int, default=640, help='Frame width (default: 640)')
    parser.add_argument('--height', type=int, default=480, help='Frame height (default: 480)')
    parser.add_argument('--fps', type=float, default=30.0, help='Target FPS (default: 30)')
    parser.add_argument('--port', type=int, default=8080, help='HTTP port (default: 8080)')
    parser.add_argument('--quality', type=int, default=85, help='JPEG quality 1-100 (default: 85)')
    args = parser.parse_args()

    cap = cv2.VideoCapture(args.index, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap = cv2.VideoCapture(args.index)
    if not cap.isOpened():
        raise SystemExit(f'ERROR: Could not open Windows camera index {args.index}.')

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, args.fps)
    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

    shared = SharedFrame()
    t = threading.Thread(target=capture_loop, args=(cap, shared, args.quality), daemon=True)
    t.start()

    server = ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(shared))
    print(f'Streaming Windows camera {args.index} ({actual_w}x{actual_h}) on http://0.0.0.0:{args.port}/video')
    print('Press Ctrl+C to stop.')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        shared.running = False
        server.server_close()
        cap.release()


if __name__ == '__main__':
    main()
