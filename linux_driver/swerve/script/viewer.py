"""Local viewer for NUC SWERVE_PREVIEW. Standard library + lcm-gen binding."""
import argparse
import json
import socket
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from wheel_preview_t import wheel_preview_t

latest = None
channel = b"SWERVE_PREVIEW\0"


def receive(sock, source):
    global latest
    times = deque(maxlen=51)
    while True:
        packet, addr = sock.recvfrom(2048)
        # Standard LCM short datagram: LC02, transport sequence, channel, message.
        if addr[0] != source or packet[:4] != b"LC02" or not packet[8:].startswith(channel):
            continue
        payload = packet[8+len(channel):]
        if len(payload) != 124:
            continue
        try:
            msg = wheel_preview_t.decode(payload)
            now = time.monotonic()
            if times and now-times[-1] > .3:
                times.clear()
            times.append(now)
            row = {key: getattr(msg,key) for key in msg.__slots__}
            row.update(source=source, hz=round((len(times)-1)/max(.001,now-times[0]),1))
            latest = (now, json.dumps(row, allow_nan=False).encode())
        except ValueError:
            continue


class Viewer(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path == "/":
            body = (Path(__file__).resolve().parent.parent / "viewer.html").read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/live":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            prev = None
            try:
                while True:
                    item = latest
                    if item is not prev or item is None or time.monotonic()-item[0] > .3:
                        fresh = item and time.monotonic()-item[0] <= .3
                        self.wfile.write(b"data: " + (item[1] if fresh else b"null") + b"\n\n")
                        self.wfile.flush()
                        prev = item
                        time.sleep(.01 if fresh else .1)
                    else:
                        time.sleep(.005)
            except OSError:
                return
        else:
            self.send_error(404)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--interface", default="192.168.123.1")
    parser.add_argument("--source", default="192.168.123.66")
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", 17668))
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                    socket.inet_aton("239.255.76.68") + socket.inet_aton(args.interface))
    server = ThreadingHTTPServer(("127.0.0.1", 8765), Viewer)
    threading.Thread(target=receive, args=(sock,args.source), daemon=True).start()
    if not args.no_browser:
        webbrowser.open("http://127.0.0.1:8765/")
    server.serve_forever()

