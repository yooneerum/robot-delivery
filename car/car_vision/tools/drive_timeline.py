#!/usr/bin/env python3
"""주행 기록(drive_*.log)에서 구간별 시간을 뽑는 도구 (담당: D 성완)

무엇을 하나?
  C의 주행 노드(car_drive)는 상태가 바뀔 때마다 "DRIVE -> TRAFFIC_STOP" 같은 줄을 남긴다.
  이 줄의 시각을 이어 붙여서, 출발(KEY1)부터 주차(PARKED)까지
  "어느 상태에서 몇 초 썼는지"를 표로 보여 준다. → 주행 12 (시간 순위) 개선용

쓰는 법 (노트북이나 Pi 어디서나, 추가 설치 없음):
  python drive_timeline.py 기록1.log 기록2.log ...      # 화면에 표 출력
  python drive_timeline.py 폴더/*.log --md 결과.md      # 마크다운 파일로도 저장
  python drive_timeline.py 기록.log --detail             # 상태가 바뀐 순서까지 모두 보기

기록을 읽기만 하고, 로봇·Pi에는 아무것도 보내지 않는다.
"""
import argparse
import glob
import re
from datetime import datetime, timedelta, timezone

KST = timezone(timedelta(hours=9))  # 기록 시각(Unix 시각)을 한국 시각으로 바꿀 때 씀

# ===== 기록 한 줄에서 필요한 부분을 꺼내는 규칙 =====
ANSI = re.compile(r'\x1b\[[0-9;]*m')                                   # 글자 색 코드 (지움)
LINE = re.compile(r'\[(\d{9,}\.\d+)\] \[car_drive\]: (.*)$')           # 시각과 주행 노드 문구
STATE_CHANGE = re.compile(r'^([A-Z_]+) -> ([A-Z_]+)$')                 # "DRIVE -> LOADING"

# 상태 이름 → 쉬운 우리말 + 성격 (움직이는 중인지, 서서 기다리는 중인지)
STATE_INFO = {
    'START_CHECK':        ('출발 자리 신호 확인', '대기'),
    'DRIVE':              ('차선 주행',          '주행'),
    'CROSSWALK_APPROACH': ('횡단보도 다가가기',   '주행'),
    'CROSSWALK_STOP':     ('횡단보도 정지',       '대기'),
    'TRAFFIC_STOP':       ('신호 대기',           '대기'),
    'SIGN_STOP':          ('표지판 정지',         '대기'),
    'LOADING':            ('상차 (로봇팔)',       '대기'),
    'MANEUVER':           ('회전 등 정해진 동작', '주행'),
    'PARK_APPROACH':      ('주차 다가가기',       '주행'),
    'PARK_STRAFE':        ('주차 옆이동',         '주행'),
    'PARK_LINE':          ('주차선 앞뒤 맞추기',  '주행'),   # C가 11-17에 추가한 상태 (옆이동 뒤 노란 띠에 맞춰 앞뒤로)
}

# 상태는 안 바뀌지만 알아 두면 좋은 사건 (문구 일부 → 이름)
EVENTS = {
    '차선 놓침': '차선 놓침 경고',      # 1초에 한 번만 찍힘 → 개수 ≈ 놓친 초
    '바닥 화살표': '바닥 화살표',
    '우회전 표지판 기억': '우회전 표지판',
}


def kst(t):
    """Unix 시각 → '16:58:12' 같은 한국 시각 글자"""
    return datetime.fromtimestamp(t, KST).strftime('%H:%M:%S')


def read_drive_lines(path):
    """기록 파일에서 주행 노드(car_drive) 줄만 (시각, 문구)로 꺼낸다"""
    out = []
    with open(path, encoding='utf-8', errors='replace') as f:   # 깨진 글자가 있어도 멈추지 않게
        for raw in f:
            m = LINE.search(ANSI.sub('', raw).rstrip())
            if m:
                out.append((float(m.group(1)), m.group(2).strip()))
    return out


def split_runs(lines):
    """한 기록 안에 출발이 여러 번 있을 수 있으니, '출발 ~ PARKED(또는 다음 출발)'으로 나눈다"""
    runs, cur = [], None
    for t, msg in lines:
        if '===== 출발' in msg:                     # KEY1을 눌러 출발한 순간 = 시간 재기 시작
            if cur:
                runs.append(cur)                     # 앞 회차가 주차 없이 끝났으면 미완주로 남김
            cur = {'start': t, 'lines': [], 'end': None}
            continue
        if cur is None:
            continue                                 # 출발 전(대기 중) 줄은 무시
        cur['lines'].append((t, msg))
        if msg.endswith('-> PARKED'):                # 주차 완료 = 시간 멈춤
            cur['end'] = t
            runs.append(cur)
            cur = None
    if cur:
        runs.append(cur)
    return runs


def analyze(run):
    """회차 하나: 상태별 머문 시간, 상태 순서, 사건 개수를 계산"""
    state, since = 'START_CHECK', run['start']       # 출발하면 먼저 신호 확인부터 함
    totals, order, events = {}, [], {}
    last_t = run['start']
    for t, msg in run['lines']:
        last_t = t
        m = STATE_CHANGE.match(msg)
        if m and m.group(2) != state:
            dur = t - since
            totals[state] = totals.get(state, 0.0) + dur
            order.append((since, state, dur))
            state, since = m.group(2), t
        for key, name in EVENTS.items():
            if key in msg:
                events[name] = events.get(name, 0) + 1
    end = run['end'] if run['end'] else last_t
    if state != 'PARKED':                            # 기록이 중간에 끝난 경우 마지막 상태도 더함
        totals[state] = totals.get(state, 0.0) + (end - since)
        order.append((since, state, end - since))
    return {
        'start': run['start'], 'end': end, 'finished': run['end'] is not None,
        'total': end - run['start'], 'totals': totals, 'order': order, 'events': events,
    }


def fmt(sec):
    """초 → '1분 26.3초' / '9.7초'"""
    return f'{int(sec // 60)}분 {sec % 60:.1f}초' if sec >= 60 else f'{sec:.1f}초'


def report(results, detail):
    """결과를 마크다운 표 글자로 만든다"""
    out = ['# 주행 구간 시간 분석', '',
           '> `car/car_vision/tools/drive_timeline.py`로 자동 생성. 시각은 한국 시각.',
           '> 시간 = KEY1 출발 로그 ~ `PARKED` 로그 (심사 초시계와 1초 안팎 차이 날 수 있음)', '']

    # ① 회차별 한 줄 요약
    out += ['## 1. 회차별 요약', '',
            '| 기록 | 출발 | 결과 | 전체 | 움직인 시간 | 서 있던 시간 | 차선 놓침 경고 |',
            '|---|---|---|---|---|---|---|']
    for name, r in results:
        move = sum(v for k, v in r['totals'].items() if STATE_INFO.get(k, ('', '주행'))[1] == '주행')
        wait = r['total'] - move
        done = '✅ 주차' if r['finished'] else '❌ 미완주'
        out.append(f"| {name} | {kst(r['start'])} | {done} | **{fmt(r['total'])}** | {fmt(move)} | "
                   f"{fmt(wait)} | {r['events'].get('차선 놓침 경고', 0)}번 |")
    out.append('')

    # ② 완주한 회차만 모아 상태별 평균 → 어디서 시간이 새는지
    done = [r for _, r in results if r['finished']]
    if done:
        out += [f'## 2. 상태별 평균 시간 (완주 {len(done)}회 기준)', '',
                '| 상태 | 뜻 | 성격 | 평균 | 최소 | 최대 | 전체 중 비율 |', '|---|---|---|---|---|---|---|']
        avg_total = sum(r['total'] for r in done) / len(done)
        keys = sorted({k for r in done for k in r['totals']},
                      key=lambda k: -sum(r['totals'].get(k, 0) for r in done))
        for k in keys:
            vals = [r['totals'].get(k, 0.0) for r in done]
            avg = sum(vals) / len(vals)
            label, kind = STATE_INFO.get(k, (k, '?'))
            out.append(f'| `{k}` | {label} | {kind} | {fmt(avg)} | {fmt(min(vals))} | '
                       f'{fmt(max(vals))} | {avg / avg_total * 100:.0f}% |')
        out += ['', f'- 완주 평균 **{fmt(avg_total)}**, 가장 빠른 회차 **{fmt(min(r["total"] for r in done))}**', '']

    # ③ 원하면 상태가 바뀐 순서까지
    if detail:
        out += ['## 3. 회차별 상태 순서', '']
        for name, r in results:
            out += [f"### {name} ({kst(r['start'])} 출발)", '', '| 시각 | 출발 후 | 상태 | 머문 시간 |', '|---|---|---|---|']
            for since, st, dur in r['order']:
                out.append(f"| {kst(since)} | {since - r['start']:.1f}초 | {STATE_INFO.get(st, (st,))[0]} (`{st}`) | {fmt(dur)} |")
            out.append('')
    return '\n'.join(out)


def main():
    ap = argparse.ArgumentParser(description='주행 기록 구간 시간 분석')
    ap.add_argument('logs', nargs='+', help='drive_*.log 파일들 (* 사용 가능)')
    ap.add_argument('--md', help='결과를 저장할 마크다운 파일 이름')
    ap.add_argument('--detail', action='store_true', help='회차별 상태 순서까지 출력')
    args = ap.parse_args()

    paths = sorted({p for pat in args.logs for p in (glob.glob(pat) or [pat])})  # 윈도우는 * 를 직접 풀어 줌
    results = []
    for p in paths:
        name = re.split(r'[\\/]', p)[-1]
        runs = split_runs(read_drive_lines(p))
        for i, run in enumerate(runs, 1):
            label = name if len(runs) == 1 else f'{name} #{i}'
            results.append((label, analyze(run)))

    text = report(results, args.detail) if results else '출발(KEY1) 기록이 있는 파일이 없습니다.'
    print(text)
    if args.md:
        with open(args.md, 'w', encoding='utf-8') as f:
            f.write(text + '\n')
        print(f'\n→ 저장: {args.md}')


if __name__ == '__main__':
    main()
