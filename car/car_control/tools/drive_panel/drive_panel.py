#!/usr/bin/env python3
"""주행 시험 패널 (C) — Pi 본체(Host)에서 실행하는 작은 웹 서버.

노트북 브라우저에서 http://<자동차 Pi IP>:8090 을 열면
  - [주행 시작] 한 번으로: LED 서버 확인 → git pull (+ 시험할 브랜치 임시 합치기) → 빌드
    → ~/.stop_ros.sh (따로) → ros2 launch (로그는 /shared/drive_MMDD_HHMM.log)
  - 주행 카메라 화면을 페이지 안에서 바로 보고
  - 주행 중 화면을 0.5초마다 저장해 두었다가, [멈추기] 뒤 "분석 묶음"(.json) 하나로 내려받는다
    → Claude 분석 페이지(artifact)에 끌어다 놓으면 장면 + 로그로 분석

연습용 도구다. 경기 중에는 쓰지 않는다 (규정 "로봇 2": 노트북 원격 조종 금지).
출발은 여전히 차의 KEY1 버튼으로 한다 (규정 3).

표준 라이브러리만 쓴다 (Pi 본체에 따로 설치할 것 없음).
설치: bash install.sh (같은 폴더)  → ~/drive_panel 로 복사하고 부팅 때 자동 실행
"""

import base64
import glob
import json
import os
import re
import secrets
import shlex
import subprocess
import threading
import time
import urllib.request
from http.cookies import SimpleCookie
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

# ===== 설정 (TODO: 실기 확인 필요 — 경로·포트는 팀 README 기준으로 적음) =====
PORT = 8090
HOME = Path.home()
REPO = HOME / 'docker/shared/team_ws/src/robot-delivery'
SHARED_HOST = HOME / 'docker/shared'            # 컨테이너 안에서는 /shared
SHARED_CTR = '/shared'
RUNS_DIR = SHARED_HOST / 'drive_runs'           # 주행마다 장면 저장 (저장소 밖)
EXEC_ROS = HOME / 'exec_ros.sh'                 # 컨테이너 이름·사용자를 여기서 찾는다
CONTAINER_OVERRIDE = os.environ.get('DRIVE_PANEL_CONTAINER', '')   # 자동으로 못 찾으면 이걸로 지정
LED_SERVER = REPO / 'car/car_comm/host/led_gpio_server.py'
STREAM_URL = 'http://127.0.0.1:8080/stream?topic=/car_drive/image_result'
FRAME_SEC = 0.5                                 # 장면 저장 간격
PIN_FILE = HOME / '.drive_panel_pin'            # 접속 번호 (같은 Wi-Fi 다른 팀이 못 누르게)
BUILD_PKGS = 'car_control car_comm'
LAUNCH = 'ros2 launch car_control car_control.launch.py'
LAUNCH_PATTERN = 'ros2 laun[c]h car_control'   # [c]: pkill 이 자기 자신을 잡지 않게
HERE = Path(__file__).resolve().parent
SAFE_ARG = re.compile(r'^[A-Za-z0-9_]+:=[A-Za-z0-9_./-]+$')
SAFE_BRANCH = re.compile(r'^[A-Za-z0-9_./-]+$')
ANSI = re.compile(r'\x1b\[[0-9;]*[A-Za-z]')     # 색 글자 코드
# 컨테이너 .zshrc 가 터미널 없이 켜질 때 내는 무해한 메시지 (11-16 점검에서 확인)
ZSHRC_NOISE = re.compile(r"can't change option: monitor|gitstatus|GITSTATUS_LOG_LEVEL|Restart Zsh to retry|^\s*exec zsh\s*$|for extra diagnostics")
IMPORTANT = re.compile(r'ERROR|WARN| -> |횡단보도|화살표|LOADING|상차|주차|출발|KEY1|process has died|로봇팔')


# ===== 컨테이너 찾기 =====
def find_container():
    """exec_ros.sh 와 똑같이 컨테이너에 들어가도록 이름·사용자·작업 폴더·셸을 꺼낸다.

    11-16 실기: exec_ros.sh 는 변수(USER_NAME="ubuntu" 등)와 줄 이음(역슬래시)으로 쓰여 있고,
    컨테이너는 `docker ps -q --filter ancestor=ros:humble-export` 로 찾는다.
    이걸 못 읽으면 root 로 들어가 ros2·~/.stop_ros.sh 를 못 찾았다.
    """
    info = {'name': '', 'opts': [], 'shell': 'zsh', 'source': ''}
    try:
        text = EXEC_ROS.read_text()
    except OSError:
        text = ''
    text = re.sub(r'\\[ \t]*\n', ' ', text)           # 줄 끝 역슬래시로 이어진 줄 합치기
    var = {}
    for m in re.finditer(r'^\s*([A-Za-z_]\w*)=(["\']?)([^"\'\n`]*)\2\s*$', text, re.M):
        if '$(' not in m.group(3):                      # 단순한 VAR="값" 만 (명령 결과 $(...) 는 뺌)
            var[m.group(1)] = m.group(3)

    def expand(s):
        for _ in range(3):                              # HOME_DIR="/home/${USER_NAME}" 처럼 겹친 것까지
            for name, value in var.items():
                s = s.replace('${%s}' % name, value).replace('$' + name, value)
        return s
    var = {k: expand(v) for k, v in var.items()}
    text = expand(text)
    for line in text.splitlines():
        if 'docker' not in line or ' exec' not in line or line.strip().startswith('#'):
            continue
        try:
            tok = shlex.split(line)
        except ValueError:
            continue
        if 'exec' not in tok:
            continue
        rest = tok[tok.index('exec') + 1:]
        opts, i = [], 0
        while i < len(rest) and rest[i].startswith('-'):
            o = rest[i]
            if o in ('-u', '--user', '-w', '--workdir', '-e', '--env', '--env-file'):
                if i + 1 < len(rest):
                    opts += [o, rest[i + 1]]
                i += 2
                continue
            if o.startswith(('--user=', '--workdir=', '--env=')):
                opts.append(o)
            i += 1   # -it, -i, -t, --privileged 등은 버림 (터미널이 없으니까)
        if i >= len(rest):
            continue
        shell = rest[i + 1] if i + 1 < len(rest) else ''
        info['shell'] = 'bash' if 'bash' in shell else 'zsh'
        info['opts'] = opts
        if not rest[i].startswith('$'):
            info['name'], info['source'] = rest[i], 'exec_ros.sh'
        elif var.get('IMAGE_NAME'):
            # exec_ros.sh 처럼 이미지로 켜진 컨테이너를 찾는다
            out = run_quiet(['docker', 'ps', '--filter', f'ancestor={var["IMAGE_NAME"]}', '--format', '{{.Names}}'])
            names = [] if out.startswith('(') else out.split()
            if names:
                info['name'], info['source'] = names[0], f'exec_ros.sh (이미지 {var["IMAGE_NAME"]})'
        break
    if CONTAINER_OVERRIDE:
        info['name'], info['source'] = CONTAINER_OVERRIDE, 'DRIVE_PANEL_CONTAINER'
    if not info['name']:
        out = run_quiet(['docker', 'ps', '--format', '{{.Names}}'])
        names = [] if out.startswith('(') else [n for n in out.split() if n]
        if len(names) == 1:
            info['name'], info['source'] = names[0], 'docker ps (켜진 컨테이너가 하나뿐)'
    if not any(o in ('-u', '--user') or o.startswith('--user=') for o in info['opts']):
        # 사용자를 못 찾으면 root 로 들어가 ROS 환경이 없다 → MentorPi 이미지 기본 사용자
        info['opts'] += ['-u', 'ubuntu', '-w', '/home/ubuntu', '-e', 'HOME=/home/ubuntu']   # TODO: 실기 확인 필요
    return info


def run_quiet(argv, timeout=15):
    try:
        return subprocess.run(argv, capture_output=True, text=True, timeout=timeout).stdout
    except Exception as e:   # noqa: BLE001 — 점검용, 실패해도 패널은 계속
        return f'({e})'


CTR = find_container()


def ctr_argv(cmd, detach=False):
    """컨테이너 안에서 셸 명령 실행. -i: .zshrc(ROS 환경, ROS_DOMAIN_ID)를 읽게 한다."""
    if not CTR['name']:
        raise RuntimeError('컨테이너를 못 찾았어요. [점검]을 눌러 보세요.')
    return ['docker', 'exec', *(['-d'] if detach else []), *CTR['opts'], CTR['name'], CTR['shell'], '-ic', cmd]


def setup_file():
    return f'{SHARED_CTR}/team_ws/install/setup.{CTR["shell"]}'


# ===== 작업 (한 번에 하나) =====
class Job:
    def __init__(self, title):
        self.title, self.state, self.lines, self.lock = title, 'running', [], threading.Lock()
        self.id = int(time.time() * 1000)

    def say(self, text):
        with self.lock:
            for ln in str(text).splitlines() or ['']:
                self.lines.append([time.time(), ln])


JOB = None
JOB_LOCK = threading.Lock()


def start_job(title, fn):
    global JOB
    with JOB_LOCK:
        if JOB and JOB.state == 'running':
            return False
        JOB = Job(title)
        job = JOB

    def body():
        try:
            fn(job)
            job.state = 'done'
        except Exception as e:   # noqa: BLE001
            job.say(f'❌ {e}')
            job.state = 'failed'
    threading.Thread(target=body, daemon=True).start()
    return True


def step(job, title, argv, ok_codes=(0,), timeout=600, cwd=None):
    job.say(f'▶ {title}')
    job.say('$ ' + (argv[-1] if argv[:2] == ['docker', 'exec'] else ' '.join(argv)))
    p = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, cwd=cwd)
    t0 = time.time()
    for line in p.stdout:
        line = ANSI.sub('', line.rstrip())
        if ZSHRC_NOISE.search(line):
            continue
        job.say('  ' + line)
        if time.time() - t0 > timeout:
            p.kill()
            raise RuntimeError(f'{title}: {timeout}초가 지나 멈췄어요')
    code = p.wait()
    if code not in ok_codes:
        raise RuntimeError(f'{title} 실패 (종료 코드 {code})')
    return code


# GitHub 받기: Pi 터미널은 VS Code 원격 접속(GIT_ASKPASS)이 로그인을 대신 넘겨줘서 되지만,
# 서비스로 도는 패널에는 그게 없다 (11-16 'could not read Username' 실패).
# → 이 저장소 읽기 전용 "배포 키"가 있으면 패널의 git 만 SSH 로 받는다. 터미널 설정은 그대로.
DEPLOY_KEY = HOME / '.ssh/drive_panel_deploy'
os.environ['GIT_TERMINAL_PROMPT'] = '0'           # 물어볼 터미널이 없으니 바로 실패
if DEPLOY_KEY.exists():
    os.environ['GIT_SSH_COMMAND'] = f'ssh -i {DEPLOY_KEY} -o IdentitiesOnly=yes -o StrictHostKeyChecking=accept-new'


def git(*args):
    via = ['-c', 'url.git@github.com:.insteadOf=https://github.com/'] if DEPLOY_KEY.exists() else []
    return ['git', *via, '-C', str(REPO), *args]


def git_net(job, title, argv):
    """GitHub 에서 받는 단계. 실패하면 배포 키 안내를 붙인다."""
    try:
        step(job, title, argv, timeout=120)
    except RuntimeError:
        if not DEPLOY_KEY.exists():
            job.say('💡 패널은 GitHub 로그인이 없어서 못 받아요. README "배포 키 만들기"를 한 번 해 주세요.')
            job.say('   그 전에는 Pi 터미널에서 git pull 한 뒤 "코드 받기·빌드 건너뛰기"로 주행하세요.')
        else:
            job.say(f'💡 배포 키({DEPLOY_KEY})로도 실패했어요. GitHub 저장소 Settings → Deploy keys 에 공개 키가 있는지 보세요.')
        raise


def git_state():
    branch = run_quiet(git('branch', '--show-current')).strip()
    head = run_quiet(git('log', '--oneline', '-1')).strip()
    merging = subprocess.run(git('rev-parse', '-q', '--verify', 'MERGE_HEAD'), capture_output=True).returncode == 0
    return {'branch': branch, 'head': head, 'merging': merging}


# ===== 주행 기록 (화면 장면 + 로그) =====
class Run:
    def __init__(self, run_id, args, git_info):
        self.id, self.args, self.git = run_id, args, git_info
        self.dir = RUNS_DIR / run_id
        (self.dir / 'frames').mkdir(parents=True, exist_ok=True)
        self.log_host = SHARED_HOST / f'drive_{run_id}.log'
        self.log_ctr = f'{SHARED_CTR}/drive_{run_id}.log'
        self.start = time.time()
        self.active = True
        self.frames = 0
        self.log = []          # [받은 시각, 줄]
        self.latest = None
        (self.dir / 'meta.json').write_text(json.dumps(
            {'id': run_id, 'start': self.start, 'args': args, 'git': git_info,
             'log': self.log_ctr}, ensure_ascii=False))
        threading.Thread(target=self.record, daemon=True).start()
        threading.Thread(target=self.tail, daemon=True).start()

    def record(self):
        """카메라 스트림(MJPEG)에서 JPEG 한 장씩 잘라 FRAME_SEC 마다 저장."""
        last_save = 0.0
        while self.active:
            try:
                with urllib.request.urlopen(STREAM_URL, timeout=5) as r:
                    buf = b''
                    while self.active:
                        chunk = r.read(16384)
                        if not chunk:
                            break
                        buf += chunk
                        a = buf.find(b'\xff\xd8')
                        b = buf.find(b'\xff\xd9', a + 2) if a >= 0 else -1
                        while a >= 0 and b >= 0:
                            self.latest = buf[a:b + 2]
                            buf = buf[b + 2:]
                            a = buf.find(b'\xff\xd8')
                            b = buf.find(b'\xff\xd9', a + 2) if a >= 0 else -1
                        if len(buf) > 4_000_000:
                            buf = buf[-1_000_000:]
                        now = time.time()
                        if self.latest and now - last_save >= FRAME_SEC:
                            (self.dir / 'frames' / f'{int(now * 1000)}.jpg').write_bytes(self.latest)
                            self.frames += 1
                            last_save = now
            except Exception:   # noqa: BLE001 — 아직 카메라가 안 켜졌으면 1초 뒤 다시
                time.sleep(1)

    def tail(self):
        """로그 파일을 따라 읽으며 줄마다 받은 시각을 붙여 둔다 (영상 장면과 시각 맞추기용)."""
        pos = 0
        with open(self.dir / 'log_times.jsonl', 'a', encoding='utf-8') as out:
            while True:
                active = self.active
                data = b''
                try:
                    with open(self.log_host, 'rb') as f:
                        f.seek(pos)
                        data = f.read()
                except FileNotFoundError:
                    pass
                end = data.rfind(b'\n') + 1
                if end:
                    for raw in data[:end].splitlines():
                        item = [time.time(), raw.decode('utf-8', 'replace')]
                        self.log.append(item)
                        out.write(json.dumps(item, ensure_ascii=False) + '\n')
                    out.flush()
                    pos += end
                if not active and not end:
                    break
                time.sleep(0.3)


RUN = None


def launch_args(opts):
    args = []
    for k in ('signs', 'video', 'led'):
        args.append(f'{k}:={"true" if opts.get(k, True) else "false"}')
    for extra in str(opts.get('extra', '')).split():
        if not SAFE_ARG.match(extra):
            raise RuntimeError(f'추가 옵션은 이름:=값 모양만 돼요: {extra}')
        args.append(extra)
    return args


def do_go(job, opts):
    global RUN
    base, test = opts.get('base', '').strip(), opts.get('test', '').strip()
    for b in (base, test):
        if b and not SAFE_BRANCH.match(b):
            raise RuntimeError(f'브랜치 이름이 이상해요: {b}')
    args = launch_args(opts)
    if RUN and RUN.active:
        do_stop(job)

    step(job, 'LED 서버 확인 (Pi 본체)', ['bash', '-c',
         f'pgrep -f led_gpio_server.py >/dev/null && echo "이미 켜져 있음" || '
         f'(cd ~ && nohup python3 -u {shlex.quote(str(LED_SERVER))} > /tmp/led_server.log 2>&1 & echo "켬")'])

    if not opts.get('skip_build'):
        if git_state()['merging']:
            step(job, '지난번 임시 합치기 되돌리기', git('merge', '--abort'))
        if base and base != git_state()['branch']:
            step(job, f'{base} 브랜치로 바꾸기', git('checkout', base))
        git_net(job, '최신 코드 받기', git('pull'))
        if test:
            git_net(job, f'{test} 받기', git('fetch', 'origin', test))
            step(job, f'{test} 임시로 합치기 (커밋 안 함)', git('merge', '--no-commit', '--no-ff', f'origin/{test}'))
        step(job, '지금 코드', git('log', '--oneline', '-1'))
        step(job, '빌드 (컨테이너)', ctr_argv(
            f'cd {SHARED_CTR}/team_ws && colcon build --symlink-install --packages-select {BUILD_PKGS}'), timeout=900)

    # ~/.stop_ros.sh 는 'ros' 가 들어간 프로세스를 모두 kill -9 → 자기 셸도 죽어 137 이 정상
    step(job, '자동 실행 앱 끄기 (~/.stop_ros.sh, 따로 실행)', ctr_argv('~/.stop_ros.sh'), ok_codes=(0, 137, 143, -9))
    time.sleep(2)

    run_id = time.strftime('%m%d_%H%M%S')
    RUN = Run(run_id, args, git_state())
    cmd = f'source {setup_file()} && exec {LAUNCH} {" ".join(args)} > {RUN.log_ctr} 2>&1'
    step(job, '주행 프로그램 켜기 (컨테이너, 백그라운드)', ctr_argv(cmd, detach=True))
    job.say(f'✅ 켜졌어요. 화면에 "대기 중"이 보이면 차의 KEY1 버튼을 눌러 출발하세요. 로그: {RUN.log_ctr}')


def do_stop(job):
    step(job, '주행 프로그램 멈추기 (Ctrl+C 와 같음)',
         ctr_argv(f'pkill -INT -f "{LAUNCH_PATTERN}" || echo "켜진 주행 프로그램 없음"'), ok_codes=(0, 1))
    for _ in range(16):
        time.sleep(0.5)
        if subprocess.run(ctr_argv(f'pgrep -f "{LAUNCH_PATTERN}" >/dev/null'), capture_output=True).returncode != 0:
            break
    else:
        job.say('8초 안에 안 꺼져서 ~/.stop_ros.sh 로 끕니다')
        step(job, '~/.stop_ros.sh', ctr_argv('~/.stop_ros.sh'), ok_codes=(0, 137, 143, -9))
    if RUN:
        time.sleep(1)
        RUN.active = False
        job.say(f'✅ 멈췄어요. 장면 {RUN.frames}장, 로그 {len(RUN.log)}줄. [분석 묶음 받기]를 누르세요.')


def do_restore(job):
    if git_state()['merging']:
        step(job, '임시 합치기 되돌리기', git('merge', '--abort'))
    else:
        job.say('되돌릴 임시 합치기가 없어요')
    step(job, '상태', git('status', '--short', '--branch'))


def do_cmdvel(job):
    step(job, '실제 모터 명령 한 번 보기', ctr_argv('timeout 5 ros2 topic echo /controller/cmd_vel --once'),
         ok_codes=(0, 124))


def do_check(job):
    job.say(f'컨테이너: {CTR["name"] or "(못 찾음)"}  찾은 곳: {CTR["source"] or "-"}  '
            f'옵션: {" ".join(CTR["opts"]) or "-"}  셸: {CTR["shell"]}')
    job.say('--- ~/exec_ros.sh ---')
    job.say(run_quiet(['cat', str(EXEC_ROS)]) or '(없음)')
    job.say('--- docker ps ---')
    job.say(run_quiet(['docker', 'ps', '--format', '{{.Names}}  {{.Image}}  {{.Status}}']))
    step(job, '컨테이너 안 ROS 확인', ctr_argv('echo ROS_DOMAIN_ID=$ROS_DOMAIN_ID; which ros2; ls ~/.stop_ros.sh'),
         ok_codes=(0, 1, 2))
    step(job, 'git', git('status', '--short', '--branch'))


def branches(fetch=True):
    """GitHub 에서 브랜치 목록을 먼저 새로 받는다 (11-16: 새 브랜치가 목록에 안 나옴).
    받기에 실패해도(배포 키 없음 등) Pi 에 있는 목록은 보여 준다."""
    note = ''
    if fetch:
        try:
            r = subprocess.run(git('fetch', '--prune', 'origin'), capture_output=True, text=True, timeout=30)
            if r.returncode != 0:
                note = 'GitHub 에서 못 받아 Pi 에 있던 목록이에요' + ('' if DEPLOY_KEY.exists() else ' (배포 키 없음)')
        except subprocess.TimeoutExpired:
            note = 'GitHub 응답이 늦어 Pi 에 있던 목록이에요'
    out = run_quiet(git('branch', '-r', '--format', '%(refname:short)'))
    names = sorted({b.removeprefix('origin/') for b in out.split() if b.startswith('origin/') and b != 'origin/HEAD'})
    return names, note


def runs_list():
    items = []
    for d in sorted(RUNS_DIR.glob('*'), reverse=True)[:15]:
        if (d / 'meta.json').exists():
            items.append({'id': d.name, 'frames': len(list((d / 'frames').glob('*.jpg')))})
    return items


def bundle(run_id, max_frames=480):
    d = RUNS_DIR / run_id
    meta = json.loads((d / 'meta.json').read_text())
    files = sorted((d / 'frames').glob('*.jpg'))
    if len(files) > max_frames:
        step_n = len(files) / max_frames
        files = [files[int(i * step_n)] for i in range(max_frames)]
    frames = [{'t': int(f.stem), 'jpg': base64.b64encode(f.read_bytes()).decode()} for f in files]
    log = []
    lt = d / 'log_times.jsonl'
    if lt.exists():
        for line in lt.read_text(encoding='utf-8').splitlines():
            try:
                t, text = json.loads(line)
                log.append({'t': int(t * 1000), 'line': text})
            except ValueError:
                pass
    return {'kind': 'drive-bundle', 'v': 1, 'id': run_id, 'start': int(meta['start'] * 1000),
            'args': meta['args'], 'git': meta['git'], 'frames': frames, 'log': log}


# ===== 접속 번호 =====
def load_pin():
    if not PIN_FILE.exists():
        PIN_FILE.write_text(f'{secrets.randbelow(900000) + 100000}\n')
        PIN_FILE.chmod(0o600)
    return PIN_FILE.read_text().strip()


PIN = load_pin()
SESSIONS = set()
FAILS = {'n': 0, 'until': 0.0}


class Handler(BaseHTTPRequestHandler):
    server_version = 'drive_panel'

    def log_message(self, *a):   # 요청마다 찍지 않음
        pass

    def authed(self):
        c = SimpleCookie(self.headers.get('Cookie', ''))
        return 'dp' in c and c['dp'].value in SESSIONS

    def send(self, code, body, ctype='application/json; charset=utf-8', extra=None):
        if isinstance(body, (dict, list)):
            body = json.dumps(body, ensure_ascii=False)
        if isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        if u.path == '/':
            return self.send(200, (HERE / 'panel.html').read_bytes(), 'text/html; charset=utf-8')
        if not self.authed():
            return self.send(401, {'error': 'pin'})
        if u.path == '/api/state':
            js, ls = int(q.get('job', 0)), int(q.get('log', 0))
            job = JOB and {'id': JOB.id, 'title': JOB.title, 'state': JOB.state, 'n': len(JOB.lines), 'lines': JOB.lines[js:]}
            run = RUN and {'id': RUN.id, 'active': RUN.active, 'frames': RUN.frames, 'start': RUN.start,
                           'n': len(RUN.log), 'lines': RUN.log[ls:]}
            return self.send(200, {'job': job, 'run': run, 'git': git_state(), 'container': CTR['name']})
        if u.path == '/api/branches':
            names, note = branches()
            return self.send(200, {'branches': names, 'note': note, 'current': git_state()['branch']})
        if u.path == '/api/runs':
            return self.send(200, runs_list())
        if u.path == '/api/bundle':
            rid = q.get('id', '')
            if not re.match(r'^[0-9_]+$', rid) or not (RUNS_DIR / rid / 'meta.json').exists():
                return self.send(404, {'error': 'no run'})
            return self.send(200, bundle(rid), extra={
                'Content-Disposition': f'attachment; filename="drive_{rid}.json"'})
        if u.path == '/stream':
            return self.proxy_stream()
        return self.send(404, {'error': 'not found'})

    def proxy_stream(self):
        try:
            up = urllib.request.urlopen(STREAM_URL, timeout=5)
        except Exception:   # noqa: BLE001
            return self.send(503, {'error': '카메라 화면이 아직 없어요 (video:=true 로 주행 프로그램을 켜야 나와요)'})
        self.send_response(200)
        self.send_header('Content-Type', up.headers.get('Content-Type', 'multipart/x-mixed-replace'))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        try:
            while True:
                chunk = up.read(16384)
                if not chunk:
                    break
                self.wfile.write(chunk)
        except Exception:   # noqa: BLE001 — 브라우저가 닫히면 끝
            pass
        finally:
            up.close()

    def do_POST(self):
        u = urlparse(self.path)
        n = int(self.headers.get('Content-Length', 0) or 0)
        try:
            data = json.loads(self.rfile.read(n) or b'{}')
        except ValueError:
            data = {}
        if u.path == '/api/login':
            if time.time() < FAILS['until']:
                return self.send(429, {'error': '잠시 뒤에 다시 해 주세요'})
            if str(data.get('pin', '')).strip() == PIN:
                FAILS['n'] = 0
                tok = secrets.token_hex(16)
                SESSIONS.add(tok)
                return self.send(200, {'ok': True}, extra={
                    'Set-Cookie': f'dp={tok}; Path=/; HttpOnly; SameSite=Strict; Max-Age=604800'})
            FAILS['n'] += 1
            if FAILS['n'] >= 5:
                FAILS['n'], FAILS['until'] = 0, time.time() + 60
            return self.send(403, {'error': '번호가 달라요'})
        if not self.authed():
            return self.send(401, {'error': 'pin'})
        actions = {
            'go': ('주행 시작', lambda j: do_go(j, data)),
            'stop': ('멈추기', do_stop),
            'restore': ('임시 합치기 되돌리기', do_restore),
            'cmdvel': ('모터 명령 보기', do_cmdvel),
            'check': ('점검', do_check),
        }
        if u.path.startswith('/api/') and u.path[5:] in actions:
            title, fn = actions[u.path[5:]]
            if u.path[5:] == 'stop' and JOB and JOB.state == 'running' and JOB.title == '주행 시작':
                return self.send(409, {'error': '주행 준비가 끝난 뒤에 멈출 수 있어요'})
            if not start_job(title, fn):
                return self.send(409, {'error': f'"{JOB.title}" 작업이 아직 진행 중이에요'})
            return self.send(200, {'ok': True})
        return self.send(404, {'error': 'not found'})


def main():
    RUNS_DIR.mkdir(parents=True, exist_ok=True)
    print(f'주행 시험 패널: http://<이 Pi IP>:{PORT}  접속 번호: {PIN_FILE} 에 있음', flush=True)
    print(f'컨테이너: {CTR["name"] or "(못 찾음)"} ({CTR["source"] or "-"})', flush=True)
    srv = ThreadingHTTPServer(('0.0.0.0', PORT), Handler)
    srv.daemon_threads = True
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if RUN:
            RUN.active = False
        srv.server_close()


if __name__ == '__main__':
    main()
