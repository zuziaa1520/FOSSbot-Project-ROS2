"""Serve a webcam as an MJPEG stream over HTTP.

Use it on a machine where the ROS container cannot open the webcam directly
(for example Windows + WSL). Run on the machine with the camera:

    pip install opencv-python
    python webcam_stream.py --camera 0 --port 8080

Then start the gesture node with:

    camera_source:=http://localhost:8080/video
"""
import argparse
from http.server import BaseHTTPRequestHandler
from http.server import ThreadingHTTPServer
import threading
import time

import cv2


class Camera:
    """Reads frames in a background thread and keeps the latest JPEG."""

    def __init__(self, index, width, height):
        self.capture = cv2.VideoCapture(index)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if not self.capture.isOpened():
            raise RuntimeError(f'Cannot open camera {index}')
        self.jpeg = None
        self.lock = threading.Lock()
        threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        while True:
            ok, frame = self.capture.read()
            if not ok:
                time.sleep(0.05)
                continue
            ok, buffer = cv2.imencode('.jpg', frame)
            if ok:
                with self.lock:
                    self.jpeg = buffer.tobytes()

    def latest(self):
        with self.lock:
            return self.jpeg


def make_handler(camera, fps):
    class StreamHandler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path != '/video':
                self.send_error(404, 'Use /video')
                return
            self.send_response(200)
            self.send_header('Content-Type',
                             'multipart/x-mixed-replace; boundary=frame')
            self.end_headers()
            try:
                while True:
                    jpeg = camera.latest()
                    if jpeg is not None:
                        self.wfile.write(b'--frame\r\n')
                        self.wfile.write(b'Content-Type: image/jpeg\r\n')
                        self.wfile.write(
                            f'Content-Length: {len(jpeg)}\r\n\r\n'.encode())
                        self.wfile.write(jpeg)
                        self.wfile.write(b'\r\n')
                    time.sleep(1.0 / fps)
            except (BrokenPipeError, ConnectionResetError):
                pass    # the client disconnected

        def log_message(self, fmt, *args):
            pass        # keep the console quiet

    return StreamHandler


def main():
    parser = argparse.ArgumentParser(
        description='Stream a webcam as MJPEG on http://<host>:<port>/video')
    parser.add_argument('--camera', '-c', type=int, default=0,
                        help='Camera index (default: 0)')
    parser.add_argument('--port', '-p', type=int, default=8080,
                        help='HTTP port (default: 8080)')
    parser.add_argument('--fps', type=float, default=15.0,
                        help='Frames per second sent (default: 15)')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    args = parser.parse_args()

    camera = Camera(args.camera, args.width, args.height)
    server = ThreadingHTTPServer(('0.0.0.0', args.port),
                                 make_handler(camera, args.fps))
    print(f'Streaming camera {args.camera} on '
          f'http://localhost:{args.port}/video (Ctrl+C to stop)')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
