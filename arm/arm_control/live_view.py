"""실시간 카메라 화면을 PC 브라우저로 보여 주는 아주 작은 웹 서버 (A 담당, 시험·티칭용).

    view = LiveView()        # 백그라운드에서 서버 시작 (포트: arm_config.LIVE_VIEW_PORT)
    view.update(frame)       # 보여 줄 화면을 바꿀 때마다 부른다 (OpenCV BGR 이미지)
    view.stop()

PC 브라우저에서: http://<로봇팔 Pi IP>:8080  (예: http://192.168.0.114:8080)
- 파이썬 기본 기능(http.server)만 써서 새로 설치할 것이 없다.
- 컨테이너는 network_mode: host 라서 Pi 의 포트로 바로 열린다.
- 보기만 하는 확인용이다 (사람이 화면을 보며 조종하지 않는다). arm-auto 에서도 켜 둔다 (2026-11-10 사용자 결정).
  경기 중 노트북 연결이 문제 될 수 있으면 대회 때는 끈다 (TODO: 팀 확인).
"""
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

import arm_config as cfg

PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>arm camera</title>
<style>body{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}
img{max-width:100%;height:auto;margin-top:8px}</style></head>
<body><div>로봇팔 그리퍼 카메라 (초록 네모 = 찾은 바구니, 노란 네모 = 집게 때문에 안 보는 곳)</div>
<img src="/stream"></body></html>""".encode("utf-8")   # 한글이 있어서 글자로 쓰고 바이트로 바꾼다


class LiveView:
    def __init__(self, port=cfg.LIVE_VIEW_PORT):
        self.jpeg = None                    # 가장 최근 화면 (JPEG 바이트)
        self.lock = threading.Lock()
        view = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_args):  # 접속할 때마다 글자가 찍히지 않게
                pass

            def do_GET(self):
                # 주소 뒤 ?... 는 무시한다 (예전에는 /stream?t=1 을 영상이 아닌 안내 페이지로 줘서 판넬에 화면이 안 떴다)
                if self.path.split("?")[0] != "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.end_headers()
                    self.wfile.write(PAGE)
                    return
                # MJPEG: 사진을 계속 이어서 보내면 브라우저가 동영상처럼 보여 준다
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        with view.lock:
                            data = view.jpeg
                        if data is not None:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + data + b"\r\n")
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError):
                    pass                    # 브라우저 창을 닫으면 끝

        self.server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        print(f"[live] 실시간 화면: http://<로봇팔 Pi IP>:{port}  (예: http://192.168.0.114:{port})")

    def update(self, frame):
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.lock:
                self.jpeg = buf.tobytes()

    def stop(self):
        self.server.shutdown()
        self.server.server_close()
