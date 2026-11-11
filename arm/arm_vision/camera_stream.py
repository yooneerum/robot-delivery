# arm/arm_vision/camera_stream.py  ← B 담당 (시험·확인용 도구. 대회 때는 쓰지 않음)
# 로봇팔 카메라 영상을 내 컴퓨터 화면으로 실시간 보낸다.
#
# 기본(추천): VS Code 원격 접속(SSH) 안으로만 보낸다.
#   - Pi 안에서만 열리는 주소(localhost)로 켜고, VS Code가 그 주소를 내 컴퓨터로 자동 연결(포트 포워딩)한다.
#   - VS Code 설정에 "remote.portsAttributes"를 넣어 두면 켜자마자 VS Code 안에 영상 창이 저절로 열린다.
#   - 와이파이의 다른 사람은 볼 수 없어서 비밀 열쇠가 필요 없다.
# --lan: VS Code 없이 같은 와이파이의 브라우저로 볼 때. 이때는 주소에 비밀 열쇠가 붙는다.
#
# 버퍼링(지연)을 줄이는 방법:
#   - 카메라 읽기를 따로 돌려서 "가장 최근 사진 1장"만 들고 있다가 보낸다 (밀린 사진을 쌓지 않음)
#   - 카메라 자체 버퍼를 1장으로 줄이고, 카메라가 압축(MJPG)해서 보내게 해 30장/초를 낸다
#   - 브라우저로는 JPEG 사진을 계속 이어 보내는 방식(MJPEG)이라 동영상 버퍼가 없다
#
# 보안:
#   - 기본은 Pi 안(localhost)에서만 열림 → 와이파이에 공개되지 않음
#   - --lan일 때는 켤 때마다 새 비밀 열쇠(token)를 만들어서, 주소에 열쇠가 맞아야만 영상을 보여 준다
#   - 시험할 때만 켜고, 다 보면 Ctrl+C로 끈다. 경기 때는 켜지 않는다 (원격 조종처럼 보일 수 있음)
#
# 사용 예 (로봇팔 Docker 컨테이너 안):
#   python3 camera_stream.py            ← VS Code 터미널에서 실행하면 영상 창이 저절로 뜸 (설정 필요)
#   python3 camera_stream.py --lan      ← 같은 와이파이 브라우저용 (열쇠 붙은 주소가 나옴)
#   python3 camera_stream.py --port 8081 --quality 60
# 주의: 카메라는 한 프로그램만 열 수 있다. car_detect.py·color_detect.py와 동시에 못 켠다.

import secrets
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2

from color_detect import open_camera, skip_warmup

# ===== 설정 =====
PORT = 8080            # 브라우저에서 들어올 문 번호
JPEG_QUALITY = 70      # 사진 화질 (낮추면 더 빠르고 흐려짐)
WIDTH, HEIGHT = 640, 480
TOKEN = secrets.token_urlsafe(8)   # 켤 때마다 바뀌는 비밀 열쇠 (--lan일 때만 씀)
USE_TOKEN = False                  # --lan이면 True


class LatestFrame:
    """카메라를 계속 읽으면서 가장 최근 사진(JPEG) 1장만 들고 있는다."""

    def __init__(self, cap=None):
        self.cap = cap                  # None이면 다른 코드가 push()로 사진을 넣어 준다 (LiveView)
        self.jpeg = None
        self.count = 0                  # 지금까지 읽은 장 수 (새 사진인지 구분용)
        self.cond = threading.Condition()
        self.running = True

    def push(self, frame):
        """사진 한 장을 JPEG로 바꿔서 "가장 최근 사진"으로 둔다."""
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            with self.cond:
                self.jpeg, self.count = buf.tobytes(), self.count + 1
                self.cond.notify_all()          # 기다리는 브라우저들에게 "새 사진 왔어" 알림

    def run(self):
        while self.running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            self.push(frame)

    def wait_new(self, last_count, timeout=1.0):
        """last_count 다음 사진이 올 때까지 기다렸다가 (사진, 번호)를 돌려준다."""
        with self.cond:
            self.cond.wait_for(lambda: self.count != last_count or not self.running, timeout)
            return self.jpeg, self.count


# 화면 페이지: 1초마다 Pi 프로그램이 살아 있는지 물어보고, 대답이 2번 연속 없으면
# (Pi에서 Ctrl+C로 끔) 영상을 지우고 창을 스스로 닫는다. 닫기가 막힌 창이면 "꺼졌어요" 안내만 남는다.
PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>로봇팔 카메라</title>
<style>body{{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}}
img{{max-width:100vw;max-height:92vh}} #off{{display:none;margin-top:30vh;font-size:20px}}</style></head>
<body><div id="top">로봇팔 카메라 (끄려면 Pi 터미널에서 Ctrl+C)</div><img id="cam" src="/stream?k={token}">
<div id="off">카메라 프로그램이 꺼졌어요. 이 창은 닫아도 돼요.</div>
<script>
let miss = 0;
setInterval(async () => {{
  try {{
    const c = new AbortController(); setTimeout(() => c.abort(), 800);
    const r = await fetch("/alive?k={token}", {{cache: "no-store", signal: c.signal}});
    miss = r.ok ? 0 : miss + 1;
  }} catch (e) {{ miss += 1; }}
  if (miss >= 2) {{
    document.getElementById("cam").remove(); document.getElementById("top").remove();
    document.getElementById("off").style.display = "block";
    window.close();
  }}
}}, 1000);
</script></body></html>"""


def make_handler(source):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):     # 접속할 때마다 찍히는 기록은 생략
            pass

        def do_GET(self):
            url = urlparse(self.path)
            if USE_TOKEN and parse_qs(url.query).get("k", [""])[0] != TOKEN:   # --lan: 열쇠가 틀리면 거절
                self.send_error(403, "wrong key")
                return
            if url.path == "/":
                body = PAGE.format(token=TOKEN).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif url.path == "/alive":                # 화면 페이지가 "아직 켜져 있어?" 물어보는 곳
                self.send_response(200)
                self.send_header("Content-Length", "2")
                self.end_headers()
                self.wfile.write(b"ok")
            elif url.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-cache, no-store")
                self.end_headers()
                last = -1
                try:
                    while source.running:
                        jpeg, last = source.wait_new(last)
                        if jpeg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                         + f"Content-Length: {len(jpeg)}\r\n\r\n".encode() + jpeg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass                          # 브라우저 창을 닫음
            else:
                self.send_error(404)
    return Handler


def my_ip():
    """같은 와이파이에서 이 Pi에 들어올 주소 (실제로 밖으로 보내지는 않음)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        return s.getsockname()[0]
    except OSError:
        return "<Pi의 IP 주소>"
    finally:
        s.close()


class LiveView:
    """다른 코드(car_detect.py 등)가 그린 화면을 내 컴퓨터로 보내는 창.
    카메라는 그 코드가 이미 열어 둔 것을 쓰고, 여기서는 update(사진)으로 받은 것만 보낸다.
        view = LiveView()        ← 켜기 (기본: Pi 안에서만 열림 → VS Code가 화면에 띄움)
        view.update(frame)       ← 보여 줄 사진 넣기 (1초에 15장까지만 보냄, Pi 부담 줄이기)
        view.stop()              ← 끄기"""

    def __init__(self, port=PORT, lan=False):
        global USE_TOKEN
        USE_TOKEN = lan
        self.source = LatestFrame()
        self.server = ThreadingHTTPServer(("0.0.0.0" if lan else "127.0.0.1", port), make_handler(self.source))
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.last = 0.0
        if lan:
            print(f"카메라 화면: 같은 와이파이 브라우저에서  http://{my_ip()}:{port}/?k={TOKEN}")
        else:
            print(f"카메라 화면: VS Code가 내 컴퓨터로 연결해서 엽니다  http://localhost:{port}/")

    def update(self, frame):
        now = time.time()
        if now - self.last >= 1 / 15:
            self.source.push(frame)
            self.last = now

    def stop(self):
        self.source.running = False
        with self.source.cond:
            self.source.cond.notify_all()
        self.server.shutdown()
        self.server.server_close()


def main():
    global PORT, JPEG_QUALITY, USE_TOKEN
    args = sys.argv[1:]
    if "--port" in args:
        PORT = int(args[args.index("--port") + 1])
    if "--quality" in args:
        JPEG_QUALITY = int(args[args.index("--quality") + 1])
    USE_TOKEN = "--lan" in args
    host = "0.0.0.0" if USE_TOKEN else "127.0.0.1"   # 기본은 Pi 안에서만 열림

    cap = open_camera()
    if not cap.isOpened():
        print("카메라를 열 수 없음 (다른 프로그램이 카메라를 쓰고 있는지 확인)")
        return
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # 카메라가 압축해서 보냄 → 30장/초
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)                              # 밀린 사진을 쌓지 않음
    skip_warmup(cap)

    source = LatestFrame(cap)
    threading.Thread(target=source.run, daemon=True).start()
    server = ThreadingHTTPServer((host, PORT), make_handler(source))
    server.daemon_threads = True
    if USE_TOKEN:
        print("같은 와이파이의 브라우저 주소창에 아래 주소를 붙여 넣으세요:")
        print(f"  http://{my_ip()}:{PORT}/?k={TOKEN}")
    else:
        print("VS Code가 아래 주소를 내 컴퓨터로 연결해서 영상 창을 엽니다:")
        print(f"  http://localhost:{PORT}/")
    print("끝내려면 Ctrl+C")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다")
    finally:
        source.running = False
        with source.cond:
            source.cond.notify_all()
        server.server_close()
        cap.release()                     # 어떤 경우에도 카메라를 놓아준다


if __name__ == "__main__":
    main()
