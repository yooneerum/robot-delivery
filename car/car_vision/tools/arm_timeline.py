#!/usr/bin/env python3
"""로봇팔 기록(arm-auto)에서 상차 단계별 시간을 뽑는 도구 (담당: D 성완, 테스트·채점)

무엇을 하나?
  자동차 기록으로는 "상차 시작 → 결과 받음"(21~70초)만 보인다.
  로봇팔 기록(run_mission.py가 남기는 줄)을 읽어서 그 안을 단계별로 나눈다.
    감지 → 정지 확인 → 바구니 맞추기 → 색 판단 → 공 싣기(시도 횟수) → 결과 전송
  → 상차에서 어디가 오래 걸리는지 숫자로 보고, 연주(A)·태연(B)이 줄일 곳을 정한다 (주행 12, 팔 6)

기록 받는 법 (로봇팔 Pi에서, 컨테이너 밖. 보기만 하는 명령):
  docker logs -t arm-auto > ~/arm_log_$(date +%m%d).txt 2>&1
  (-t 를 붙이면 줄마다 시각이 붙어 자동차 기록과 맞춰 볼 수 있다)

쓰는 법 (노트북, 추가 설치 없음):
  python arm_timeline.py arm_log_1116.txt
  python arm_timeline.py arm_log_1116.txt --md 결과.md

기록을 읽기만 하고, 로봇팔·자동차에는 아무것도 보내지 않는다.
"""
import argparse
import re
from datetime import datetime, timedelta, timezone

KST = timezone(timedelta(hours=9))

# ===== 기록 한 줄의 시각 읽기 =====
DOCKER_T = re.compile(r'^(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d(?:\.\d+)?)Z\s?(.*)$')  # docker logs -t 가 붙인 시각 (UTC)
MISSION_T = re.compile(r'^\[\s*(\d+\.\d)s\]\s?(.*)$')                            # run_mission.py 의 "[ 12.3s] ..."
MOVE_TIME = re.compile(r"⏱ '(.+?)' 도착 ([\d.]+)초 \+ 처짐 보정 \d+번 ([\d.]+)초")   # 팔 한 번 이동에 걸린 시간

# ===== 단계 표시 문구 (run_mission.py 의 say() 문구 일부) =====
MARKS = [
    ('도착', '자동차 도착'),
    ('정지', '자동차가 멈췄습니다'),
    ('바구니', '바구니 맞춤'),
    ('바구니실패', '바구니를 찾지 못해'),
    ('색', '바구니 공 색:'),
    ('색실패', '색을 확신하지 못해'),
    ('싣기끝', '상차 성공'),
    ('싣기끝', '상차 실패'),
    ('전송', "결과 '"),
]

# 단계 이름: (시작 표시, 끝 표시, 쉬운 설명)
PHASES = [
    ('도착', '정지', '감지 → 자동차 정지 확인'),
    ('정지', '바구니', '바구니 찾아 맞추기'),
    ('바구니', '색', '반쪽 공 색 판단'),
    ('색', '싣기끝', '공 집기·넣기 (재시도 포함)'),
    ('싣기끝', '전송', '결과 전송 → ACK'),
]


def parse_time(text):
    """시각 글자 → 초 단위 숫자. docker 시각은 나노초까지 있어서 마이크로초까지만 자름"""
    head, _, frac = text.partition('.')
    dt = datetime.strptime(head, '%Y-%m-%dT%H:%M:%S').replace(tzinfo=timezone.utc)
    return dt.timestamp() + (float('0.' + frac[:6]) if frac else 0.0)


def read_lines(path):
    """(시각 또는 None, 시각 종류, 문구) 목록. 시각이 없는 줄은 바로 앞 시각을 이어 씀"""
    out, last, kind = [], None, None
    with open(path, encoding='utf-8', errors='replace') as f:
        for raw in f:
            line = re.sub(r'\x1b\[[0-9;]*m', '', raw.rstrip('\n'))   # 색 코드 지움
            m = DOCKER_T.match(line)
            if m:
                last, kind, line = parse_time(m.group(1)), 'abs', m.group(2)
            m2 = MISSION_T.match(line)
            if m2:
                if kind != 'abs':                                     # docker 시각이 없으면 프로그램 시작 후 초를 씀
                    last, kind = float(m2.group(1)), 'rel'
                line = m2.group(2)
            out.append((last, kind, line))
    return out


def split_cycles(lines):
    """'자동차 도착'부터 '결과 전송'까지를 상차 한 번(회차)으로 묶는다"""
    cycles, cur = [], None
    for t, kind, msg in lines:
        if '자동차 도착' in msg:
            if cur:
                cycles.append(cur)
            cur = {'marks': {}, 'moves': [], 'tries': 0, 'miss_grip': 0, 'center_steps': 0, 'search': 0,
                   'result': None, 'kind': kind, 'start': t}
        if cur is None:
            continue
        for key, word in MARKS:
            if word in msg and key not in cur['marks']:
                cur['marks'][key] = t
        if re.search(r'공 싣기 \d+차 시도', msg):
            cur['tries'] += 1
        if '헛잡았습니다' in msg:
            cur['miss_grip'] += 1
        if re.search(r'맞추기 \d+:', msg):
            cur['center_steps'] += 1
        if '바구니 둘러보기' in msg:          # 지난번 자리에서 바구니가 안 보여 옆으로 찾아다닌 횟수
            cur['search'] += 1
        m = MOVE_TIME.search(msg)
        if m:
            cur['moves'].append((m.group(1), float(m.group(2)) + float(m.group(3))))
        if "결과 '" in msg:
            cur['result'] = 'success' if "'success'" in msg else 'fail'
            cur['acked'] = '자동차가 받음' in msg
            cycles.append(cur)
            cur = None
    if cur:
        cycles.append(cur)
    return cycles


def fmt(sec):
    return '-' if sec is None else f'{sec:.1f}초'


def when(c):
    if c['start'] is None:
        return '?'
    if c['kind'] == 'abs':
        return datetime.fromtimestamp(c['start'], KST).strftime('%m-%d %H:%M:%S')
    return f"시작 후 {c['start']:.0f}초"


def report(cycles):
    out = ['# 로봇팔 상차 단계별 시간', '',
           '> `car/car_vision/tools/arm_timeline.py`로 자동 생성. 기록 시각은 `docker logs -t` 기준(한국 시각).', '']
    head = '| 회차 | 시각 | 결과 | ' + ' | '.join(p[2] for p in PHASES) + ' | 정지 확인 → 전송 | 시도 | 헛잡음 | 바구니 둘러보기 | 맞추기 횟수 |'
    out += ['## 1. 회차별', '', head, '|' + '---|' * (len(PHASES) + 8)]   # 칸 수 = 회차·시각·결과 3 + 단계 5 + 나머지 5
    sums = {p[2]: [] for p in PHASES}
    for i, c in enumerate(cycles, 1):
        mk = c['marks']
        row = []
        for a, b, name in PHASES:
            d = mk[b] - mk[a] if a in mk and b in mk and mk[a] is not None and mk[b] is not None else None
            row.append(fmt(d))
            if d is not None:
                sums[name].append(d)
        total = mk['전송'] - mk['정지'] if '전송' in mk and '정지' in mk and None not in (mk['전송'], mk['정지']) else None
        res = {'success': '✅ 성공', 'fail': '❌ 실패', None: '… 끝 없음'}[c['result']]
        out.append(f"| {i} | {when(c)} | {res} | " + ' | '.join(row) +
                   f" | **{fmt(total)}** | {c['tries']} | {c['miss_grip']} | {c['search']} | {c['center_steps']} |")
    out += ['', '## 2. 단계별 평균', '', '| 단계 | 평균 | 최소 | 최대 | 회차 수 |', '|---|---|---|---|---|']
    for _, _, name in PHASES:
        v = sums[name]
        if v:
            out.append(f'| {name} | {fmt(sum(v) / len(v))} | {fmt(min(v))} | {fmt(max(v))} | {len(v)} |')
    # 팔 이동 중 오래 걸린 동작 (어느 자세로 가는 데 시간이 드는지)
    moves = {}
    for c in cycles:
        for name, sec in c['moves']:
            moves.setdefault(name, []).append(sec)
    if moves:
        out += ['', '## 3. 팔 이동별 평균 시간 (도착 + 처짐 보정)', '', '| 자세 | 평균 | 횟수 |', '|---|---|---|']
        for name, v in sorted(moves.items(), key=lambda kv: -sum(kv[1]) / len(kv[1])):
            out.append(f'| `{name}` | {fmt(sum(v) / len(v))} | {len(v)} |')
    return '\n'.join(out)


def main():
    ap = argparse.ArgumentParser(description='로봇팔 상차 단계별 시간 분석')
    ap.add_argument('logs', nargs='+', help='docker logs -t arm-auto 로 받은 파일')
    ap.add_argument('--md', help='결과를 저장할 마크다운 파일')
    args = ap.parse_args()
    cycles = [c for p in args.logs for c in split_cycles(read_lines(p))]
    text = report(cycles) if cycles else "'자동차 도착' 줄이 없습니다. arm-auto 기록이 맞는지 확인하세요."
    print(text)
    if args.md:
        with open(args.md, 'w', encoding='utf-8') as f:
            f.write(text + '\n')
        print(f'\n→ 저장: {args.md}')


if __name__ == '__main__':
    main()
