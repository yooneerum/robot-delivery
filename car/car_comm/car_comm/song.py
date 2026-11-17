#!/usr/bin/env python3
# 글자로 적은 멜로디를 부저 음으로 바꾸기 (D 성완)
#
# 적는 법: 음과 길이를 띄어쓰기로 나눠 적는다
#   음   : 도 레 미 파 솔 라 시  (쉼 = 쉬기)
#          뒤에 #  → 반음 올림 (예: 파#)
#          뒤에 ^  → 한 옥타브 위 (예: 도^),  ^^ → 두 옥타브 위
#          뒤에 _  → 한 옥타브 아래 (예: 솔_)
#   길이 : 1=온음표 2=2분음표 4=4분음표 8=8분음표 16=16분음표, 뒤에 . 이면 1.5배 (예: 4.)
#   예)  "도4 미4 솔4 도^2"   "솔8 쉼8 솔8 쉼8 솔^2."
#
# 부저 규칙 (11-16 실기): 한 음이 0.2초보다 짧으면 안 울림 → 짧은 음은 0.2초로 늘린다
# 11-17: 음 끝의 쉬는 시간(GAP)을 음 길이 "안에" 넣는다 (전에는 음마다 0.05초씩 더해져 느리게 들림)

import re
import sys
import time

# 기본 옥타브 음 높이 (Hz). 높은 옥타브라 작은 부저에서도 또렷하게 들림 (도 = 1047Hz)
BASE = {"도": 1047, "레": 1175, "미": 1319, "파": 1397, "솔": 1568, "라": 1760, "시": 1976}
SHARP = 2 ** (1 / 12)           # 반음 = 주파수 약 1.06배
MIN_SEC = 0.2                   # 부저가 울리는 가장 짧은 길이 (11-16 실기)
MAX_FREQ = 8000                 # 너무 높은 소리는 부저가 못 냄  # TODO: 실기 확인 필요
NOTE = re.compile(r"^(도|레|미|파|솔|라|시|쉼)(#?)(\^*|_*)(1|2|4|8|16)(\.?)$")


def parse(text, bpm=120, gap=0.05):
    """ "도4 미8" 같은 글자 → [(높이 Hz, 울리는 초, 다음 음까지 초), ...]. 쉼은 높이 0.
    울리는 초 = 음 길이 - 쉬는 시간(gap), 다만 부저 한계 MIN_SEC보다 짧게는 안 함.
    잘못 적은 음이 있으면 ValueError (어느 음이 틀렸는지 알려 줌)."""
    beat = 60.0 / bpm           # 4분음표 한 개 길이 (초)
    notes = []
    for word in text.split():
        m = NOTE.match(word)
        if not m:
            raise ValueError(f"'{word}'를 못 읽었어요. 예) 도4  파#8  솔^2.  쉼4")
        name, sharp, octave, length, dot = m.groups()
        sec = beat * 4 / int(length) * (1.5 if dot else 1.0)
        if name == "쉼":
            notes.append((0, 0.0, sec))             # 쉼: 아무것도 안 울리고 기다리기만
            continue
        freq = BASE[name] * (SHARP if sharp else 1.0)
        if octave.startswith("^"):
            freq *= 2 ** len(octave)
        elif octave.startswith("_"):
            freq /= 2 ** len(octave)
        on = max(sec - gap, MIN_SEC)                # 울리는 시간 (끝에 gap만큼 쉼)
        slot = max(sec, on + gap)                   # 다음 음까지 (짧은 음만 조금 늘어남)
        notes.append((min(int(round(freq)), MAX_FREQ), on, slot))
    return notes


def length_sec(notes):
    """멜로디 전체 길이 (초)"""
    return sum(slot for _, _, slot in notes)


def main():
    """들어 보기: ros2 run car_comm song_test "도4 미4 솔4 도^2" [빠르기]
    확장보드 노드(ros_robot_controller)가 켜져 있어야 소리가 난다."""
    import rclpy
    from rclpy.node import Node
    from ros_robot_controller_msgs.msg import BuzzerState

    args = [a for a in sys.argv[1:] if not a.startswith("--ros-args")]
    if not args:
        print('사용법: ros2 run car_comm song_test "도4 미4 솔4 도^2" [빠르기 BPM, 기본 120]')
        print("우리 팀 기본 멜로디 이름으로도 됨: start / arm / loaded / park")
        return
    from car_comm import status_node as sn          # 팀 기본 멜로디 가져오기
    songs = {"start": sn.START_SONG, "arm": sn.ARM_SONG,
             "loaded": sn.LOADED_SONG, "park": sn.PARK_SONG}
    text = songs.get(args[0], args[0])
    song_bpm = sn.START_BPM if args[0] == "start" else sn.BPM   # 출발 멜로디만 빠르기 135
    bpm = float(args[1]) if len(args) > 1 else (song_bpm if args[0] in songs else 120)
    notes = parse(text, bpm, sn.GAP)                # 틀리면 여기서 바로 알려 줌
    print(f"{len(notes)}개 음, 약 {length_sec(notes):.1f}초: {text}")

    rclpy.init()
    node = Node("song_test")
    pub = node.create_publisher(BuzzerState, sn.BUZZER_TOPIC, 5)
    t0 = time.monotonic()
    while pub.get_subscription_count() == 0:        # 보드 노드를 찾을 때까지 기다림
        if time.monotonic() - t0 > 5.0:
            print("보드 노드(ros_robot_controller)가 안 보여요. 켜져 있는지 확인하세요")
            break
        time.sleep(0.1)
    try:
        t = time.monotonic()                        # 다음 음을 낼 시각 (밀림이 쌓이지 않게 더해 감)
        for freq, on, slot in notes:
            if freq > 0:                            # 쉼은 아무것도 안 보내고 기다리기만
                pub.publish(BuzzerState(freq=freq, on_time=on, off_time=sn.GAP, repeat=1))
            t += slot
            time.sleep(max(0.0, t - time.monotonic()))
    except KeyboardInterrupt:
        pass                                        # 보낸 음은 0.5초 안에 저절로 멈춤
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
