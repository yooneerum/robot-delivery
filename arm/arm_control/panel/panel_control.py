"""로봇팔 조작 프로그램 (조작 판넬의 '조작 모드'에서 컨테이너 안에서 돈다, 2026-11-17 연주 요청).

    보통은 직접 켜지 않는다. 판넬(panel_host.py) 화면의 [조작 모드] 버튼이 아래처럼 켠다:
    docker compose -f docker/docker-compose.arm.yml run -d --rm --name arm-panel arm \
        python3 -u arm/arm_control/panel/panel_control.py

하는 일
  - 팔 카메라 화면: http://<Pi IP>:8080 (live_view, 바구니 표시 포함)
  - 명령 받기:     http://<Pi IP>:8090/api/...  (판넬 페이지의 버튼이 보낸다)
      대기 자세, 안전 종료, 앞뒤·좌우·위아래 조금씩 옮기기, 그리퍼 열기/닫기,
      저장한 자세로 이동, 지금 자리를 자세로 저장, 고개(손목) 각도별 사진, 상차 1번 시험
  - 명령은 한 번에 하나씩 차례로 한다 (모터에 두 명령이 겹쳐 가지 않게)

주의
  - 시험·티칭용이다. 경기 중에는 쓰지 않는다 (규정 '로봇 2': 사람·노트북의 원격 조종 금지).
  - arm-auto 와 같이 켤 수 없다 (카메라·모터를 같이 못 씀). 판넬이 알아서 하나만 켠다.
  - docker stop arm-panel(또는 판넬의 [종료]) → 안전 종료 (대기 → 접힌 자세 → 토크 끄기).
"""
import json
import queue
import shutil
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import cv2  # noqa: E402

import arm_config as cfg  # noqa: E402
import arm_kinematics as kin  # noqa: E402
from arm_eye import BallEye, basket_color_in, find_ball_in  # noqa: E402
from arm_motion import Arm, save_pose_raw  # noqa: E402
from live_view import LiveView  # noqa: E402
from soarm import robot as soarm_robot  # noqa: E402

API_PORT = 8090                               # 명령 받는 포트 (카메라 화면은 8080)
SNAP_DIR = Path(__file__).resolve().parent.parent / "snapshots"
WRIST = 4                                     # 손목을 위아래로 꺾는 관절 (고개 각도 사진)
TICKS_PER_DEG = 4096 / 360                    # 모터 원시값 1° ≈ 11.4
JOG_STEPS_MM = (2, 5, 10, 20)                 # 화면에서 고를 수 있는 한 번 이동 거리
JOINT_STEPS_DEG = (1, 2, 5, 10)               # 모터 하나씩 돌릴 때 한 번에 몇 도
SPEED_MIN, SPEED_MAX = 50, 3000               # 판넬에서 정할 수 있는 모터 속도 (서보 단위, 3000 = 최대)
STATUS_EVERY_SEC = 1.5                        # 쉬는 동안 모터 상태(각도·온도·부하)를 다시 읽는 간격


class Controller:
    """명령을 차례로 실행하는 일꾼. 모터를 읽고 쓰는 것은 이 일꾼 스레드만 한다."""

    def __init__(self):
        self.eye = BallEye(view=LiveView())
        self.arm = Arm(eye=self.eye)
        self.jobs = queue.Queue()
        self.busy = None                       # 지금 하는 명령 이름 (None = 쉬는 중)
        self.target = None                     # 지금 관절 목표 (앞뒤좌우 옮기기·저장 기준)
        self.pose = None                       # 마지막으로 간 저장 자세 이름
        self.gripper_open = False
        self.last = "준비됨"                    # 마지막 결과 글 (화면에 보여 줌)
        self.photos = []                       # 마지막 고개 각도 사진 파일 이름
        self.state = {}                        # 화면에 보여 줄 값 (일꾼이 명령 끝날 때마다 갱신)
        # 판넬에서 팔을 움직일 때 쓰는 모터별 속도 (주행 코드 arm_config 값은 안 바뀜). 그리퍼(6)는 그리퍼 속도로 시작
        self.speeds = {j: cfg.SPEED_SLOW for j in range(1, 6)}
        self.speeds[6] = cfg.GRIPPER_SPEED
        self.refreshed = 0.0
        self.quit = threading.Event()
        threading.Thread(target=self._work, daemon=True).start()
        self.submit("ready", {})               # 켜면 먼저 대기 자세로

    # ── 명령 받기 (웹 서버 스레드) ─────────────────────────────
    def submit(self, cmd, args):
        if self.busy is not None or not self.jobs.empty():
            return False, f"아직 '{self.busy}' 하는 중이에요. 끝나면 다시 눌러 주세요"
        self.jobs.put((cmd, args))
        return True, f"'{cmd}' 시작"

    def set_speeds(self, speeds):
        """모터별 속도 바꾸기 (모터에 바로 쓰지 않고, 다음 판넬 이동부터 적용 → 웹 스레드에서 불러도 안전)"""
        changed = []
        for key, value in (speeds or {}).items():
            j, v = int(key), int(float(value))
            if j not in self.speeds:
                continue
            self.speeds[j] = max(SPEED_MIN, min(SPEED_MAX, v))
            changed.append(f"{j}번 {self.speeds[j]}")
        return True, "속도: " + (", ".join(changed) if changed else "바뀐 것 없음")

    # ── 명령 실행 (일꾼 스레드) ───────────────────────────────
    def _work(self):
        while not self.quit.is_set():
            try:
                cmd, args = self.jobs.get(timeout=0.2)
            except queue.Empty:
                # 쉬는 동안에도 가끔 모터 상태를 읽어 화면을 새로 고친다 (모터를 읽는 건 이 스레드만)
                if time.time() - self.refreshed > STATUS_EVERY_SEC:
                    self._refresh()
                continue
            self.busy = cmd
            t0 = time.time()
            try:
                msg = getattr(self, f"cmd_{cmd}")(**args)
                self.last = f"{cmd}: {msg} ({time.time() - t0:.1f}초)"
            except Exception as e:                      # 한 명령이 실패해도 프로그램은 계속
                self.last = f"{cmd} 실패: {e}"
            print(f"[panel] {self.last}", flush=True)
            self.busy = None
            self._refresh()

    def _refresh(self):
        """화면용 값 갱신 (모터를 읽으므로 일꾼 스레드에서만 부른다)"""
        self.refreshed = time.time()
        try:
            motors = list(self.arm.bot.status().values())   # 모터마다 위치·각도·온도·전압·부하·토크
            pos = {m["id"]: m["position"] for m in motors}
            grip = self.arm.bot.gripper_percent()
        except Exception:
            motors, pos, grip = [], {}, None
        tip = None
        if self.target is not None:
            p, _r = kin.fk(self.target)
            tip = [round(v * 100, 1) for v in p]           # cm
        self.state = {"positions": pos, "gripper": grip, "tip_cm": tip, "pose": self.pose,
                      "poses": sorted(self.arm.bot.poses()), "photos": self.photos,
                      "motors": motors, "speeds": self.speeds, "joint_steps": JOINT_STEPS_DEG}

    def _move(self, targets, label, sag=True):
        """판넬 이동: 모터마다 판넬에서 정한 속도(self.speeds)로 보내고 도착을 기다린다.
        sag=True 면 처짐 보정도 한다 (자세를 다듬어 저장할 때 jog_pose 와 같은 정확도)"""
        bot = self.arm.bot
        bot._require_locked(list(targets))
        for j in targets:
            bot._set_speed(j, self.speeds.get(j, cfg.SPEED_SLOW))
        goals = {j: bot._clamp(j, p) for j, p in targets.items()}
        bot._goals = goals                                   # wait_until_settled 가 이 목표를 기다린다
        bot.driver.set_all_positions(goals)
        if not bot.wait_until_settled(tolerance_deg=cfg.PRECISE_TOLERANCE_DEG, timeout=cfg.MOVE_TIMEOUT_SEC,
                                      still_sec=cfg.SETTLE_STILL_SEC):
            print(f"[panel] 경고: '{label}' 에 {cfg.MOVE_TIMEOUT_SEC}초 안에 도착하지 못했습니다", flush=True)
        elif sag and cfg.SAG_CORRECTION and 6 not in targets:
            self.arm._fix_sag(targets)
        return goals

    def _current_target(self):
        """앞뒤좌우 옮기기 기준: 마지막 목표, 없으면 지금 관절 위치"""
        if self.target is None:
            pos = self.arm.bot.positions()
            self.target = {j: pos[j] for j in range(1, 6) if pos.get(j) is not None}
        return self.target

    def cmd_ready(self):
        self.arm.go_ready()
        self.target = self.arm._pose_targets(cfg.READY_POSE)
        self.pose = cfg.READY_POSE
        return "대기 자세"

    def cmd_shutdown(self):
        self.arm.shutdown()                    # 대기 → 접힌 자세 → 토크 끄기 → 연결 해제
        self.quit.set()                        # 프로그램을 끝낸다 (컨테이너도 끝남)
        return "안전 종료 (토크 꺼짐). 다시 쓰려면 [조작 모드]를 다시 누르세요"

    def cmd_jog(self, direction, step_mm=5):
        step_mm = float(step_mm)
        if step_mm not in JOG_STEPS_MM:
            return f"이동 거리는 {JOG_STEPS_MM} mm 중 하나만 됩니다"
        target = self._current_target()
        forward, left, up = kin.directions(target)
        vec = {"forward": forward, "back": -forward, "left": left, "right": -left,
               "up": up, "down": -up}[direction]
        delta = vec * step_mm / 1000.0
        new = kin.nudge(target, delta)
        note = ""
        if new is None:
            # 기울기를 지킨 채로는 못 가면 기울기를 조금 풀어서 간다 (jog_pose 와 같음)
            new = kin.nudge(target, delta, keep_tilt=False)
            note = " (그리퍼 기울기를 조금 풀어서)"
        if new is None:
            return "그쪽으로는 더 갈 수 없어요 (팔이 닿지 않음)"
        target.update(new)
        self._move(target, "판넬 이동")                      # 모터별로 판넬에서 정한 속도
        return f"{direction} {step_mm:.0f}mm{note}"

    def cmd_joint(self, joint, deg):
        """모터 하나만 deg 도 돌린다 (1 몸통 ~ 5 손목 돌리기, 6 그리퍼). 가동 범위 밖이면 끝에서 멈춘다"""
        joint, deg = int(joint), float(deg)
        if joint not in range(1, 7):
            return "모터 번호는 1~6 이에요"
        if abs(deg) not in JOINT_STEPS_DEG:
            return f"한 번에 {JOINT_STEPS_DEG} 도 중 하나만 됩니다"
        if joint == 6:
            now = self.arm.bot.positions().get(6)
        else:
            now = self._current_target().get(joint)
        if now is None:
            return f"{joint}번 모터 위치를 읽지 못했어요"
        want = round(now + deg * TICKS_PER_DEG)
        goal = self.arm.bot._clamp(joint, want)
        if goal == now:
            return f"{joint}번은 더 갈 수 없어요 (가동 범위 끝)"
        self._move({joint: goal}, f"{joint}번 모터")
        if joint != 6:
            self.target[joint] = goal                        # 앞뒤좌우 옮기기·저장 기준도 같이 바꿈
        note = " (가동 범위 끝에서 멈춤)" if goal != want else ""
        return f"{joint}번 {deg:+.0f}°{note}, 속도 {self.speeds[joint]}"

    def cmd_grip(self, open):
        self.gripper_open = bool(open)
        self.arm.grip(cfg.GRIPPER_OPEN if self.gripper_open else cfg.GRIPPER_CLOSE)
        return "그리퍼 열기" if self.gripper_open else "그리퍼 닫기"

    def cmd_goto(self, name):
        if not self.arm.has_pose(name):
            return f"'{name}' 자세가 없어요"
        # 공·바구니 자세는 jog_pose 처럼 위에서부터 내려간다 (옆에서 들어가며 부딪히지 않게)
        if not name.startswith("above_") and self.arm.has_pose(f"above_{name}"):
            self._move(self.arm._pose_targets(f"above_{name}"), f"above_{name}", sag=False)
        self.target = self.arm._pose_targets(name)
        self._move(self.target, name)                        # 모터별로 판넬에서 정한 속도
        self.pose = name
        return f"'{name}' 로 이동"

    def cmd_save(self, name):
        name = str(name).strip()
        if not name or not all(c.isalnum() or c == "_" for c in name):
            return "자세 이름은 영어·숫자·_ 만 됩니다"
        if self.target is None:
            return "먼저 자세로 이동하거나 옮긴 뒤 저장하세요"
        # 실수로 덮어써도 되돌릴 수 있게 poses.json 을 먼저 복사해 둔다
        src = Path(soarm_robot.POSES_FILE)
        backup = src.with_name(f"poses.json.bak_panel_{time.strftime('%H%M%S')}")
        shutil.copy(src, backup)
        save_pose_raw(self.arm.bot, name, self.target)
        msg = f"'{name}' 저장 (예전 파일 백업: {backup.name})"
        if name in cfg.BALL_COLORS:
            # 공 자세는 수직으로 ABOVE_LIFT_M 위도 above_<색> 으로 같이 저장 (jog_pose 와 같음)
            above = kin.nudge(self.target, [0.0, 0.0, cfg.ABOVE_LIFT_M])
            if above is not None:
                raw = dict(self.target)
                raw.update(above)
                save_pose_raw(self.arm.bot, f"above_{name}", raw)
                msg += f", above_{name} 도 저장"
        self.pose = name
        return msg

    def cmd_tilt(self, angles):
        """대기 자세에서 손목을 꺾어 가며 사진 저장 (scripts/tilt_ready_photos.py 와 같은 시험)"""
        angles = [float(a) for a in angles][:12]
        self.arm.go_ready()
        base = self.arm._pose_targets(cfg.READY_POSE)
        tag = time.strftime("%H%M%S")
        SNAP_DIR.mkdir(exist_ok=True)
        saved, seen, limited = [], [], []
        for angle in angles:
            targets = dict(base)
            want = round(base[WRIST] + angle * TICKS_PER_DEG)
            # 손목 가동 범위 밖이면 모터가 한계에서 멈춘다 → 같은 사진이 찍히므로 알려 준다
            # (2026-11-17 실기: 대기 자세 손목이 위쪽 한계 근처라 + 쪽은 약 16° 까지만 감. +30~60 이 모두 같은 사진)
            targets[WRIST] = self.arm.bot._clamp(WRIST, want)
            if targets[WRIST] != want:
                limited.append(f"{angle:+.0f}°")
            self.arm._go_targets(targets, cfg.SPEED_SLOW, f"손목 {angle:+.0f}°", precise=False,
                                 tolerance=cfg.LOOK_TOLERANCE_DEG)
            time.sleep(0.5)                                  # 화면 흔들림이 가라앉게
            frame = self.eye.frame()
            if frame is None:
                continue
            out = frame.copy()
            ball = find_ball_in(frame)
            text = "no ball"
            if ball is not None:
                color = basket_color_in(frame)
                cv2.circle(out, (int(ball[0]), int(ball[1])), 30, (255, 0, 255), 3)
                text = f"ball {color} ({ball[0]:.0f},{ball[1]:.0f})"
                seen.append(f"{angle:+.0f}°({color})")
            cv2.putText(out, f"wrist {angle:+.0f} deg  {text}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 255, 255), 2)
            name = f"tilt_{tag}_{'p' if angle >= 0 else 'm'}{abs(angle):02.0f}.jpg"
            cv2.imwrite(str(SNAP_DIR / name), out)
            saved.append(name)
        self.arm.go_ready()
        self.target = base
        self.pose = cfg.READY_POSE
        self.photos = saved
        lo = (self.arm.bot._clamp(WRIST, 0) - base[WRIST]) / TICKS_PER_DEG      # 갈 수 있는 범위 (도)
        hi = (self.arm.bot._clamp(WRIST, 4095) - base[WRIST]) / TICKS_PER_DEG
        msg = f"사진 {len(saved)}장. 반쪽 공 보인 각도: {', '.join(seen) if seen else '없음'}"
        msg += f". 손목은 {lo:+.0f}° ~ {hi:+.0f}° 까지 갈 수 있어요 (- = 고개 들기, + = 숙이기)"
        if limited:
            msg += f". ⚠ {', '.join(limited)} 는 손목 한계에서 멈춰 같은 사진이에요"
        return msg

    def cmd_burst(self, seconds=10, fps=3):
        """지금 자세 그대로(팔은 안 움직임) seconds 초 동안 1초에 fps 장씩 사진을 저장한다 (2026-11-17 연주 요청).
        새 대기 자세에서 자동차가 지나가는 장면을 남겨 B 가 감지 숫자(정지선 등)를 맞출 수 있게 (#121).
        저장: snapshots/burst_<시각>_<번호>.jpg (원본) + burst_<시각>_<번호>_mark.jpg (자동차 감지 기준선 표시)"""
        seconds = max(1.0, min(30.0, float(seconds)))
        fps = max(1.0, min(5.0, float(fps)))
        # 자동차 감지(B)의 지금 기준값을 읽어 사진에 선으로 그린다 (읽기만, car_detect.py 는 안 바꿈)
        try:
            import car_detect as cd
            marks = {"stop": cd.STOP_LINE_X, "min": cd.STOP_LINE_MIN_X, "roi": cd.CAR_ROI, "entry": cd.ENTRY_RIGHT_FRAC}
        except Exception as e:
            print(f"[panel] car_detect 기준값을 못 읽어 선 없이 저장합니다 ({e})", flush=True)
            marks = {}
        tag = time.strftime("%H%M%S")
        SNAP_DIR.mkdir(exist_ok=True)
        saved = []
        t_end = time.time() + seconds
        n = 0
        while time.time() < t_end:
            t_next = time.time() + 1.0 / fps
            frame = self.eye.frame()
            if frame is not None:
                n += 1
                raw = f"burst_{tag}_{n:02d}.jpg"
                cv2.imwrite(str(SNAP_DIR / raw), frame)
                cv2.imwrite(str(SNAP_DIR / raw.replace(".jpg", "_mark.jpg")), self._draw_marks(frame, marks, n))
                saved.append(raw.replace(".jpg", "_mark.jpg"))
            time.sleep(max(0.0, t_next - time.time()))
        self.photos = saved
        return (f"사진 {n}장 저장 (burst_{tag}_01~{n:02d}.jpg 원본 + _mark 표시본). 팔은 그대로. "
                f"첫 장이 빈 도로가 되게, 누른 뒤 자동차를 보내면 돼요")

    @staticmethod
    def _draw_marks(frame, marks, n):
        """자동차 감지 기준선을 그린 복사본: 하늘색 = 정지선, 주황 = 왼쪽 끝 한계, 노랑 = 감지 영역 아래 끝, 분홍 = 오른쪽 입구 띠"""
        out = frame.copy()
        h, w = out.shape[:2]
        roi = marks.get("roi")
        if roi:
            y = int(roi[3] * h)
            cv2.line(out, (0, y), (w, y), (0, 255, 255), 2)
        if marks.get("entry"):
            x = int(marks["entry"] * w)
            cv2.line(out, (x, 0), (x, int((roi[3] if roi else 1.0) * h)), (255, 0, 255), 1)
        if marks.get("min") is not None:
            cv2.line(out, (int(marks["min"]), 0), (int(marks["min"]), h), (0, 140, 255), 1)
        if marks.get("stop") is not None:
            cv2.line(out, (int(marks["stop"]), 0), (int(marks["stop"]), h), (255, 255, 0), 2)
        text = f"#{n}  stop {marks.get('stop')}  min {marks.get('min')}  roi-bottom {roi[3] if roi else '-'}  entry {marks.get('entry')}"
        cv2.putText(out, text, (8, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        return out

    def cmd_load_once(self):
        """상차 1번 시험 (run_mission 의 상차와 같은 순서, 자동차 통신은 없음). 자동차를 미리 세워 둔다"""
        arm, eye = self.arm, self.eye
        arm.go_ready()
        t0 = time.time()
        # 대기 자세 화면에서 바구니 자리를 재서 넘긴다 (주행과 같이 기록이 쌓이고, 쌓이면 첫 자리 계산에 씀)
        ready_xy = eye.basket_at_ready() if cfg.READY_BASKET_START else None
        print(f"[panel] 대기 자세 화면의 바구니 자리: {ready_xy}", flush=True)
        shift = arm.locate_basket(ready_xy=ready_xy)
        t_align = time.time() - t0
        if shift is None:
            arm.go_ready()
            return f"바구니를 찾지 못했어요 ({t_align:.1f}초)"
        color = eye.read_basket_color(reuse=True)
        t_color = time.time() - t0
        if color is None:
            arm.go_ready()
            return "색을 확신하지 못해 공을 집지 않았어요"
        before, spot = eye.basket_area(color, frames=eye.last_vote_frames)

        def is_loaded():
            if cfg.SKIP_LOADED_CHECK:
                return True
            return arm.check_loaded(color, before, spot)

        ok, tries = arm.load_with_retry(color, is_loaded, shift)
        t_done = time.time() - t0
        arm.go_ready()
        self.target = arm._pose_targets(cfg.READY_POSE)
        self.pose = cfg.READY_POSE
        return (f"{'성공' if ok else '실패'} ({tries}번 시도, {color}) — 맞추기 {t_align:.1f}초, "
                f"색 {t_color - t_align:.1f}초, 집기·넣기 {t_done - t_color:.1f}초, 전체 {t_done:.1f}초")


def make_handler(ctl):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):          # 요청마다 글자가 찍히지 않게
            pass

        def _send(self, code, data):
            body = json.dumps(data, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Access-Control-Allow-Origin", "*")   # 판넬 페이지(8000)에서 부르게
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.end_headers()
            self.wfile.write(body)

        def do_OPTIONS(self):                   # 브라우저가 POST 전에 먼저 묻는 요청
            self._send(200, {})

        def do_GET(self):
            if self.path.startswith("/api/state"):
                data = dict(ctl.state)
                data.update({"busy": ctl.busy, "last": ctl.last, "jog_steps": JOG_STEPS_MM})
                self._send(200, data)
            else:
                self._send(404, {"error": "없는 주소"})

        def do_POST(self):
            if not self.path.startswith("/api/cmd"):
                self._send(404, {"error": "없는 주소"})
                return
            try:
                n = int(self.headers.get("Content-Length", 0))
                req = json.loads(self.rfile.read(n) or b"{}")
                cmd = req.get("cmd")
                args = req.get("args") or {}
                if cmd == "speeds":                      # 속도 값만 바꾼다 (모터를 안 건드려서 바로 처리)
                    ok, msg = ctl.set_speeds(args.get("speeds"))
                    self._send(200, {"ok": ok, "msg": msg})
                    return
                if not hasattr(ctl, f"cmd_{cmd}"):
                    self._send(400, {"ok": False, "msg": f"모르는 명령: {cmd}"})
                    return
                ok, msg = ctl.submit(cmd, args)
                self._send(200, {"ok": ok, "msg": msg})
            except Exception as e:
                self._send(400, {"ok": False, "msg": f"잘못된 요청: {e}"})

    return Handler


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def main():
    signal.signal(signal.SIGTERM, stop_signal)
    ctl = Controller()
    server = ThreadingHTTPServer(("0.0.0.0", API_PORT), make_handler(ctl))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"[panel] 조작 프로그램 켜짐: 명령 {API_PORT}, 카메라 {cfg.LIVE_VIEW_PORT}", flush=True)
    try:
        while not ctl.quit.is_set():
            time.sleep(0.3)
    except KeyboardInterrupt:
        print("[panel] 종료 신호를 받았습니다", flush=True)
        # 하던 명령이 끝날 때까지 잠깐 기다린 뒤 안전 종료
        for _ in range(100):
            if ctl.busy is None:
                break
            time.sleep(0.1)
        ctl.arm.shutdown()
    finally:
        server.shutdown()
        ctl.eye.close()
        print("[panel] 끝", flush=True)


if __name__ == "__main__":
    main()
