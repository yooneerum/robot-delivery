"""로봇팔 조작 판넬 (로컬 웹사이트) — 로봇팔 Pi '본체'에서 실행한다 (2026-11-17 연주 요청).

    cd ~/robot-delivery-a
    python3 arm/arm_control/panel/panel_host.py            (끄기: Ctrl+C)
    PC 브라우저에서: http://192.168.0.114:8000
    보기 전용 (주행 중 결과만 볼 때): http://192.168.0.114:8000/view
      → 조작 칸 없음. 꺼져 있을 때 '주행·경기 모드 켜기'만 된다 (켜진 뒤 끄기·바꾸기는 조작 화면에서)

파이썬 기본 기능만 쓴다 (새로 설치할 것 없음). 컨테이너가 아니라 Pi 본체에서 돌아야
docker 로 arm-auto / 조작 프로그램을 켜고 끄고, 기록을 읽을 수 있다.

화면에서 할 수 있는 것
  - 모드 바꾸기: 주행 모드(arm-auto + 화면) / 경기 모드(arm-auto, 화면 끔) / 조작 모드(panel_control.py) / 모두 끄기
    → 카메라·모터는 한 프로그램만 쓸 수 있어서, 판넬이 항상 하나만 켜 둔다
  - 카메라: 팔 카메라(8080), 주행 모드에서는 자동차 감지 화면(8081)도
  - 조작 모드 버튼: 대기 자세, 안전 종료, 앞뒤·좌우·위아래, 그리퍼, 자세로 이동, 지금 자리 저장,
    고개 각도별 사진, 상차 1번 시험 (명령은 panel_control.py 가 8090 에서 받는다)
  - 주행 기록: 상차마다 정지 위치·맞추기 횟수·색·구간별 시간 (arm-auto 기록에서 뽑음)
  - Pi 상태: CPU 온도·부하·메모리·디스크, 모터 온도, 자동차 통신, 카메라 USB 끊김 횟수
  - 실시간 기록(로그), 도착·고개 각도 사진

주의: 시험·티칭용이다. 경기 중에는 판넬로 팔을 조작하지 않는다 (규정 '로봇 2': 원격 조종 금지).
"""
import json
import os
import re
import shutil
import subprocess
import threading
import time
import urllib.request
from datetime import datetime, timedelta, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

PORT = 8000
HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]                                  # ~/robot-delivery-a
COMPOSE = ["docker", "compose", "-f", "docker/docker-compose.arm.yml"]
RACE = ["-f", "docker/docker-compose.arm.race.yml"]
AUTO_NAME = "arm-auto"
PANEL_NAME = "arm-panel"
PHOTO_DIRS = {"vision": REPO / "arm/arm_vision/snapshots",     # 자동차 도착 사진 (B 의 car_detect)
              "arm": REPO / "arm/arm_control/snapshots"}       # 고개 각도·디버그 사진 (A)
KST = timezone(timedelta(hours=9))
# 판넬 주소 → Pi 안의 카메라 화면 (판넬이 대신 받아 전달, _relay)
CAMS = {"/cam/arm": "http://127.0.0.1:8080/stream",       # 팔 카메라 (live_view)
        "/cam/car": "http://127.0.0.1:8081/stream"}       # 자동차 감지 화면 (B, Pi 안에서만 열림)


# 판넬에서 보고 바꿀 수 있는 '주행 속도' 설정 (arm_config.py 의 숫자 한 줄씩). (최소, 최대, 설명)
CONFIG_FILE = REPO / "arm/arm_control/arm_config.py"
CONFIG_KEYS = {
    "SPEED_NORMAL": (100, 3000, "빈손으로 옮길 때 (공 집으러·대기 자세·둘러보기)"),
    "SPEED_SLOW": (100, 3000, "공·바구니 위 정밀 동작 (집기·놓기)"),
    "CENTER_SPEED": (100, 3000, "바구니 맞추기 이동"),
    "GRIPPER_SPEED": (100, 3000, "그리퍼 열고 닫기"),
    "ACCEL": (0, 254, "가속도 (출발·정지할 때 얼마나 빨리 속도를 올리고 내릴지)"),
}
CONFIG_RE = r"^({key}\s*=\s*)(-?[\d.]+)(.*)$"            # '이름 = 숫자  # 설명' 의 숫자만 바꾼다


def read_config():
    text = CONFIG_FILE.read_text(encoding="utf-8")
    out = {}
    for key, (lo, hi, desc) in CONFIG_KEYS.items():
        m = re.search(CONFIG_RE.format(key=key), text, re.M)
        out[key] = {"value": float(m.group(2)) if m else None, "min": lo, "max": hi, "desc": desc}
    return out


def write_config(key, value):
    """arm_config.py 의 숫자 한 줄을 바꾼다. 바꾸기 전 파일을 data/ 에 백업. arm-auto 를 다시 켜야 적용"""
    if key not in CONFIG_KEYS:
        return False, f"바꿀 수 없는 설정: {key}"
    lo, hi, _desc = CONFIG_KEYS[key]
    try:
        value = int(float(value))
    except (TypeError, ValueError):
        return False, "숫자를 적어 주세요"
    if not lo <= value <= hi:
        return False, f"{key} 는 {lo}~{hi} 사이만 됩니다"
    text = CONFIG_FILE.read_text(encoding="utf-8")
    new, n = re.subn(CONFIG_RE.format(key=key), lambda m: f"{m.group(1)}{value}{m.group(3)}", text, count=1, flags=re.M)
    if n != 1:
        return False, f"arm_config.py 에서 {key} 줄을 못 찾았어요"
    backup = REPO / f"arm/arm_control/data/arm_config.py.bak_panel_{time.strftime('%H%M%S')}"
    shutil.copy(CONFIG_FILE, backup)
    CONFIG_FILE.write_text(new, encoding="utf-8")
    return True, f"{key} = {value} 저장 (예전 파일 백업: {backup.name}). arm-auto·조작 모드를 다시 켜야 적용돼요"


class CamReader:
    """카메라 화면(MJPEG)을 뒤에서 계속 읽어 '가장 최근 한 장'을 들고 있는다.
    카메라 쪽 프로그램이 다시 켜지거나(모드 바꾸기) 연결이 끊기면 1초 뒤 저절로 다시 연결한다.
    → 페이지는 이 한 장을 계속 다시 받으므로, 화면이 멈춘 채로 남지 않는다 (2026-11-17: 조작 모드를 다시 켠 뒤 화면 멈춤)
    아무도 안 볼 때는 읽지 않는다 (마지막으로 요청한 뒤 IDLE_SEC 지나면 연결을 닫음)."""
    IDLE_SEC = 10

    def __init__(self, src):
        self.src = src
        self.jpeg, self.when, self.asked = None, 0.0, 0.0
        self.lock = threading.Lock()
        threading.Thread(target=self._loop, daemon=True).start()

    def latest(self):
        """(가장 최근 사진, 몇 초 전) — 처음 부르면 읽기 시작"""
        self.asked = time.time()
        with self.lock:
            return self.jpeg, time.time() - self.when

    def _loop(self):
        while True:
            if time.time() - self.asked > self.IDLE_SEC:      # 보는 사람이 없으면 쉰다
                time.sleep(0.3)
                continue
            try:
                with urllib.request.urlopen(self.src, timeout=5) as s:
                    buf = b""
                    while time.time() - self.asked <= self.IDLE_SEC:
                        chunk = s.read(16384)
                        if not chunk:
                            break                               # 카메라 쪽이 끊음 → 다시 연결
                        buf += chunk
                        # JPEG 한 장 = FF D8 ... FF D9. 다 받은 마지막 장만 남긴다
                        end = buf.rfind(b"\xff\xd9")
                        start = buf.rfind(b"\xff\xd8", 0, end) if end > 0 else -1
                        if start >= 0:
                            with self.lock:
                                self.jpeg, self.when = buf[start:end + 2], time.time()
                            buf = buf[end + 2:]
                        if len(buf) > 2_000_000:                # 이상한 데이터가 쌓이면 버림
                            buf = b""
            except Exception:
                pass                                            # 아직 안 켜졌거나 끊김 → 잠깐 뒤 다시
            time.sleep(1.0)


CAM_READERS = {path: CamReader(src) for path, src in CAMS.items()}

# ── 화면 연속 저장 (주행 모드에서도 됨, 2026-11-17 연주 요청) ──────────────
# 판넬이 받아 보고 있는 화면(팔 카메라 8080, 자동차 감지 8081)을 그대로 저장한다.
# 카메라를 직접 열지 않으므로 arm-auto 가 돌고 있어도 된다 (주행에는 영향 없음, 보기만).
# 주행 모드의 8081 사진에는 B 의 감지 표시(정지선·앞쪽 끝·car-like %)가 그려져 있다.
burst = {"busy": False, "msg": "", "files": []}


def start_burst(seconds, fps):
    seconds = max(1.0, min(60.0, float(seconds)))
    fps = max(1.0, min(5.0, float(fps)))

    def work():
        burst.update(busy=True, msg=f"{seconds:.0f}초 동안 저장 중...", files=[])
        d = PHOTO_DIRS["arm"]
        d.mkdir(parents=True, exist_ok=True)
        tag = time.strftime("%H%M%S")
        last = {}
        # 화면을 처음 받기 시작할 때 잠깐 걸린다 (보는 사람이 없으면 CamReader 가 쉬고 있음)
        for reader in CAM_READERS.values():
            reader.latest()
        time.sleep(1.0)
        n, t_end = 0, time.time() + seconds
        try:
            while time.time() < t_end:
                t_next = time.time() + 1.0 / fps
                n += 1
                for path, reader in CAM_READERS.items():
                    jpeg, age = reader.latest()
                    if jpeg is None or age > 2.0 or jpeg == last.get(path):   # 화면이 없거나 멈춰 있으면 건너뜀
                        continue
                    last[path] = jpeg
                    name = f"burst_{tag}_{n:02d}_{path.rsplit('/', 1)[-1]}.jpg"     # 예: burst_201500_03_car.jpg
                    (d / name).write_bytes(jpeg)
                    burst["files"].append(name)
                time.sleep(max(0.0, t_next - time.time()))
            cams = sorted({f.rsplit("_", 1)[-1][:-4] for f in burst["files"]})
            burst["msg"] = (f"사진 {len(burst['files'])}장 저장 (burst_{tag}_*, 화면: {', '.join(cams) or '없음'})"
                            if burst["files"] else "저장한 사진이 없어요 (켜진 화면이 없음: 경기 모드·모두 끔에서는 화면이 없어요)")
        finally:
            burst["busy"] = False

    threading.Thread(target=work, daemon=True).start()

switching = {"busy": False, "msg": ""}                  # 모드 바꾸는 중인지 (arm-auto 끄는 데 수십 초)


# ── docker ────────────────────────────────────────────────────────────
def sh(args, timeout=60):
    """명령 실행 → (성공 여부, 출력 글)
    보통 출력과 오류 출력을 한 줄기로 합쳐 받는다: docker logs 는 print 를 보통 출력, ROS 기록을 오류 출력으로 내서
    따로 받으면 줄 순서가 섞인다 (상차 시각을 ROS 기록 줄에서 읽으므로 순서가 중요)"""
    try:
        r = subprocess.run(args, cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                           timeout=timeout)
        return r.returncode == 0, r.stdout.strip()
    except Exception as e:
        return False, str(e)


def running(name):
    ok, out = sh(["docker", "ps", "--filter", f"name=^{name}$", "--format", "{{.Names}}"], timeout=10)
    return ok and out.strip() == name


def current_mode():
    if running(PANEL_NAME):
        return "control"
    if running(AUTO_NAME):
        return "auto"
    return "off"


def run_logs(name, max_lines=3000):
    """컨테이너 기록 중 '마지막으로 켠 뒤' 부분만 (loaded calibration 줄부터)"""
    ok, out = sh(["docker", "logs", "--tail", str(max_lines), name], timeout=20)
    if not ok and not out:
        return []
    lines = out.splitlines()
    start = 0
    for i, line in enumerate(lines):
        if "loaded calibration" in line:
            start = i
    return lines[start:]


def set_mode(mode):
    """모드 바꾸기 (뒤에서 실행: arm-auto 안전 종료에 최대 30초 걸림)"""
    def work():
        switching.update(busy=True, msg=f"'{mode}' 로 바꾸는 중...")
        try:
            # 1) 지금 켜진 것 끄기 (둘 다 안전 종료: 대기 → 접힌 자세 → 토크 끄기)
            if mode != "control" and running(PANEL_NAME):
                sh(["docker", "stop", "-t", "30", PANEL_NAME], timeout=60)
            if running(AUTO_NAME):
                sh(COMPOSE + ["stop", AUTO_NAME], timeout=60)
            # 2) 새로 켜기
            if mode == "auto":
                ok, out = sh(COMPOSE + ["up", "-d", "--force-recreate", AUTO_NAME], timeout=120)
            elif mode == "race":
                ok, out = sh(COMPOSE + RACE + ["up", "-d", "--force-recreate", AUTO_NAME], timeout=120)
            elif mode == "control":
                # 조작 모드를 다시 누르면 새 코드로 다시 켠다: 먼저 안전 종료(stop) 한 뒤, 남은 것이 있으면 지움
                if running(PANEL_NAME):
                    sh(["docker", "stop", "-t", "30", PANEL_NAME], timeout=60)
                sh(["docker", "rm", "-f", PANEL_NAME], timeout=20)
                ok, out = sh(COMPOSE + ["run", "-d", "--rm", "--name", PANEL_NAME, "arm",
                                        "python3", "-u", "arm/arm_control/panel/panel_control.py"], timeout=120)
            else:
                ok, out = True, ""
            switching["msg"] = f"'{mode}' 완료" if ok else f"'{mode}' 실패: {out[-300:]}"
        finally:
            switching["busy"] = False
    threading.Thread(target=work, daemon=True).start()


# ── 주행 기록 뽑기 ────────────────────────────────────────────────────
T_RE = re.compile(r"^\[\s*([\d.]+)s\]\s*(.*)")
EPOCH_RE = re.compile(r"\[INFO\] \[(\d{10})\.\d+\]")
STEP_RE = re.compile(r"\[arm\] 맞추기 \d+:")             # '맞추기 1: ...' 줄 (맞추기 횟수 세기)


def parse_runs(lines):
    """arm-auto 기록 → 상차마다 한 줄 (정지 위치, 맞추기 횟수, 색, 구간별 시간)"""
    runs, cur = [], None
    arrive_px = stop_line = None
    last_epoch = None
    for line in lines:
        m = EPOCH_RE.search(line)
        if m:
            last_epoch = int(m.group(1))
        if "도착 판단:" in line:
            a = re.search(r"앞쪽 끝 (\d+)px \(정지선 (\d+)\)", line)
            if a:
                arrive_px, stop_line = int(a.group(1)), int(a.group(2))
        if STEP_RE.search(line) and cur is not None:
            cur["steps"] += 1
        if "유격 대책" in line and cur is not None:
            cur["backlash"] += 1
        m = T_RE.match(line)
        if not m:
            continue
        t, text = float(m.group(1)), m.group(2)
        if text.startswith("자동차가 멈췄습니다"):
            cur = {"time": datetime.fromtimestamp(last_epoch, KST).strftime("%H:%M:%S") if last_epoch else "",
                   "t_stop": t, "arrive_px": arrive_px, "stop_line": stop_line, "car_x": None,
                   "steps": 0, "backlash": 0, "color": None, "result": None, "tries": None,
                   "align": None, "color_sec": None, "load": None, "total": None}
            runs.append(cur)
        elif cur is None:
            continue
        elif text.startswith("자동차 앞쪽 끝 x ="):
            cur["car_x"] = int(re.search(r"(\d+)px", text).group(1))
        elif text.startswith("바구니 맞춤"):
            cur["t_align"] = t
            cur["align"] = round(t - cur["t_stop"], 1)
        elif text.startswith("바구니 공 색:"):
            cur["color"] = text.split(":")[1].split("→")[0].strip()
            cur["t_color"] = t
            if "t_align" in cur:
                cur["color_sec"] = round(t - cur["t_align"], 1)
        elif text.startswith("상차 성공") or text.startswith("상차 실패"):
            cur["result"] = "성공" if "성공" in text else "실패"
            tries = re.search(r"(\d+)번 시도", text)
            cur["tries"] = int(tries.group(1)) if tries else None
            cur["total"] = round(t - cur["t_stop"], 1)
            if "t_color" in cur:
                cur["load"] = round(t - cur["t_color"], 1)
            cur = None
        elif text.startswith("바구니를 찾지 못해") or text.startswith("바구니 공 색을 확신하지 못해"):
            cur["result"] = "못 함"
            cur["total"] = round(t - cur["t_stop"], 1)
            cur = None
    for r in runs:
        r.pop("t_align", None)
        r.pop("t_color", None)
    return runs


# ── Pi 상태 ───────────────────────────────────────────────────────────
def read(path, default=""):
    try:
        return Path(path).read_text().strip()
    except Exception:
        return default


def pi_status(lines):
    st = {}
    temp = read("/sys/class/thermal/thermal_zone0/temp")
    st["cpu_temp"] = round(int(temp) / 1000, 1) if temp.isdigit() else None
    load = read("/proc/loadavg").split()
    st["load"] = load[0] if load else None
    st["cpus"] = os.cpu_count()
    mem = {}
    for line in read("/proc/meminfo").splitlines():
        k, v = line.split(":", 1)
        mem[k] = int(v.split()[0])
    if mem.get("MemTotal"):
        st["mem_used_pct"] = round(100 * (1 - mem.get("MemAvailable", 0) / mem["MemTotal"]))
    du = shutil.disk_usage("/")
    st["disk_used_pct"] = round(100 * du.used / du.total)
    ok, thr = sh(["vcgencmd", "get_throttled"], timeout=5)
    st["throttled"] = thr.split("=")[-1] if ok else None              # 0x0 이면 전압·온도 문제 없음
    # 기록에서 뽑는 것
    st["motor_temp"] = next((ln.split("]", 1)[1].strip() for ln in reversed(lines) if "[온도]" in ln), None)
    comm = next((ln for ln in reversed(lines) if "자동차와 연결" in ln), "")
    st["car_comm"] = "연결됨" if "연결됨" in comm else ("끊김" if "끊김" in comm else "모름")
    st["camera_reopen"] = sum("카메라를 닫고 다시 엽니다" in ln for ln in lines)
    st["false_wait"] = sum("멈췄다는 답이 없어 팔을 움직이지 않습니다" in ln for ln in lines)
    return st


def photo_list(limit=40):
    items = []
    for key, d in PHOTO_DIRS.items():
        if d.is_dir():
            for p in d.glob("*.jpg"):
                items.append((p.stat().st_mtime, key, p.name))
    items.sort(reverse=True)
    return [{"dir": k, "name": n, "time": datetime.fromtimestamp(t, KST).strftime("%m-%d %H:%M:%S")}
            for t, k, n in items[:limit]]


# ── 웹 서버 ───────────────────────────────────────────────────────────
class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_args):
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        if not isinstance(body, bytes):
            body = json.dumps(body, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        url = urlparse(self.path)
        q = parse_qs(url.query)
        if url.path in ("/", "/view"):
            # /view = 보기 전용 (모드 버튼·조작 칸을 숨긴다. 주행 중 결과만 볼 때 실수로 끄지 않게)
            self._send(200, (HERE / "page.html").read_bytes(), "text/html; charset=utf-8")
        elif url.path == "/api/status":
            mode = current_mode()
            lines = run_logs(PANEL_NAME if mode == "control" else AUTO_NAME)
            self._send(200, {"mode": mode, "switching": switching, "pi": pi_status(lines), "burst": burst})
        elif url.path == "/api/log":
            n = int(q.get("n", ["200"])[0])
            name = PANEL_NAME if current_mode() == "control" else AUTO_NAME
            self._send(200, {"name": name, "lines": run_logs(name)[-n:]})
        elif url.path == "/api/runs":
            self._send(200, {"runs": parse_runs(run_logs(AUTO_NAME, 20000))})
        elif url.path == "/api/config":
            self._send(200, {"config": read_config()})
        elif url.path == "/api/photos":
            self._send(200, {"photos": photo_list()})
        elif url.path in CAMS:
            self._relay(CAMS[url.path])
        elif url.path.endswith(".jpg") and url.path[:-4] in CAMS:
            # 최신 한 장 (/cam/arm.jpg). 페이지가 이걸 계속 다시 받아서, 끊겨도 저절로 이어진다
            jpeg, age = CAM_READERS[url.path[:-4]].latest()
            if jpeg is None:
                self._send(503, {"error": "카메라 화면이 아직 없어요"})
            else:
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Frame-Age", f"{age:.1f}")       # 몇 초 전 화면인지 (멈춤 표시용)
                self.send_header("Access-Control-Expose-Headers", "X-Frame-Age")
                self.end_headers()
                self.wfile.write(jpeg)
        elif url.path.startswith("/photo/"):
            parts = unquote(url.path).split("/")              # /photo/<dir>/<name>
            d = PHOTO_DIRS.get(parts[2]) if len(parts) == 4 else None
            name = parts[3] if len(parts) == 4 else ""
            # 다른 폴더 파일을 열지 못하게 이름만 허락 (../ 금지)
            if d is None or "/" in name or ".." in name or not name.endswith(".jpg") or not (d / name).is_file():
                self._send(404, {"error": "사진 없음"})
            else:
                self._send(200, (d / name).read_bytes(), "image/jpeg")
        else:
            self._send(404, {"error": "없는 주소"})

    def _relay(self, src):
        """Pi 안의 카메라 화면(MJPEG)을 받아 브라우저로 그대로 전달한다.
        자동차 감지 화면(8081, B 의 camera_stream)은 Pi 안(127.0.0.1)에서만 열려서 PC 가 직접 못 본다
        → 판넬(8000)이 대신 받아서 보내 준다. 팔 카메라(8080)도 같은 길로 보낸다."""
        try:
            upstream = urllib.request.urlopen(src, timeout=5)
        except Exception:
            self._send(503, {"error": "카메라 화면이 아직 안 켜졌어요"})
            return
        self.send_response(200)
        self.send_header("Content-Type", upstream.headers.get("Content-Type", "multipart/x-mixed-replace; boundary=frame"))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            while True:
                chunk = upstream.read(16384)
                if not chunk:
                    break
                self.wfile.write(chunk)
        except Exception:
            pass                                       # 브라우저를 닫았거나 카메라가 꺼짐
        finally:
            upstream.close()

    def do_POST(self):
        url = urlparse(self.path)
        if url.path == "/api/burst":
            # 화면 연속 저장: 팔·주행을 건드리지 않고 보기만 하므로 보기 전용 화면에서도 된다
            n = int(self.headers.get("Content-Length", 0))
            req = json.loads(self.rfile.read(n) or b"{}")
            if burst["busy"]:
                self._send(200, {"ok": False, "msg": "아직 저장하는 중이에요"})
                return
            try:
                start_burst(req.get("seconds", 15), req.get("fps", 3))
            except (TypeError, ValueError):
                self._send(400, {"ok": False, "msg": "초·장 수를 숫자로 적어 주세요"})
                return
            self._send(200, {"ok": True, "msg": "화면 연속 저장 시작"})
            return
        if url.path == "/api/config":
            # 주행 속도 바꾸기 (보기 전용 화면에서는 안 됨)
            if urlparse(self.headers.get("Referer", "")).path == "/view":
                self._send(403, {"ok": False, "msg": "보기 전용 화면에서는 설정을 바꿀 수 없어요"})
                return
            n = int(self.headers.get("Content-Length", 0))
            req = json.loads(self.rfile.read(n) or b"{}")
            ok, msg = write_config(req.get("key"), req.get("value"))
            self._send(200, {"ok": ok, "msg": msg})
            return
        if url.path != "/api/mode":
            self._send(404, {"error": "없는 주소"})
            return
        n = int(self.headers.get("Content-Length", 0))
        mode = (json.loads(self.rfile.read(n) or b"{}")).get("mode")
        # 보기 전용 페이지(/view)에서는 '꺼져 있을 때 주행·경기 모드 켜기'만 된다 (한 번 더 막기)
        #   → 주행 중에 실수로 끄거나 다시 켜거나 조작 모드로 바꾸지 않게
        if urlparse(self.headers.get("Referer", "")).path == "/view":
            if mode not in ("auto", "race"):
                self._send(403, {"ok": False, "msg": "보기 전용 화면에서는 켜기만 할 수 있어요"})
                return
            if current_mode() != "off":
                self._send(403, {"ok": False, "msg": "이미 켜져 있어요 (끄거나 바꾸려면 조작 화면에서)"})
                return
        if mode not in ("auto", "race", "control", "off"):
            self._send(400, {"ok": False, "msg": f"모르는 모드: {mode}"})
            return
        if switching["busy"]:
            self._send(200, {"ok": False, "msg": "아직 모드를 바꾸는 중이에요"})
            return
        set_mode(mode)
        self._send(200, {"ok": True, "msg": f"'{mode}' 로 바꾸기 시작"})


def main():
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    server.daemon_threads = True
    print(f"[panel] 판넬: http://<로봇팔 Pi IP>:{PORT}  (예: http://192.168.0.114:{PORT})  끄기: Ctrl+C", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[panel] 판넬 끔 (arm-auto·조작 프로그램은 켜진 그대로)", flush=True)
        server.server_close()


if __name__ == "__main__":
    main()
