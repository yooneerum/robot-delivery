"""팀 공통 토픽 이름 불러오기 (C의 car_control/topics.py와 같은 방식).

토픽 이름은 저장소의 interfaces/topics.py (B 담당) 상수를 쓴다.
컨테이너에 이미 'interfaces'라는 ROS 패키지가 있어 import 이름이 겹치므로,
파이썬 import 대신 파일 경로로 직접 읽는다.
B가 폴더를 team_interfaces로 바꾸기로 했으므로 두 이름을 모두 찾는다.
못 찾으면 CLAUDE.md 4절 값을 임시로 쓴다.
"""
import importlib.util
import os

# 파일을 못 찾았을 때 쓸 임시 값 (CLAUDE.md 4절과 같음)
_FALLBACK = dict(
    TOPIC_STOP_REQUEST='/arm/stop_request',
    TOPIC_LOAD_RESULT='/arm/load_result',
    TOPIC_CAR_STOPPED='/car/stopped',
    TOPIC_LOAD_ACK='/car/load_ack',
    TOPIC_LED_CMD='/led_cmd',
    TOPIC_SIGN='/car/sign',
    TOPIC_CROSSWALK='/car/crosswalk',
    TOPIC_TRAFFIC='/car/traffic',
    TOPIC_ARROW='/car/arrow',
    TOPIC_START_SWITCH='/start_switch',
)

_FOLDERS = ('team_interfaces', 'interfaces')   # TODO: B가 이름을 바꾸면 'interfaces'는 지운다


def _candidate_paths():
    roots = []
    env = os.environ.get('ROBOT_DELIVERY_ROOT')     # 저장소 위치를 직접 알려 줄 때
    if env:
        roots.append(env)
    # colcon build --symlink-install 이면 이 파일의 진짜 위치는 저장소 안이다 → 위로 올라가며 찾기
    here = os.path.dirname(os.path.realpath(__file__))
    for _ in range(5):
        here = os.path.dirname(here)
        roots.append(here)
    for folder in _FOLDERS:
        for root in roots:
            yield os.path.join(root, folder, 'topics.py')


def load():
    """(토픽 값 dict, 읽은 파일 경로 또는 None)을 돌려준다."""
    for path in _candidate_paths():
        if os.path.isfile(path):
            spec = importlib.util.spec_from_file_location('team_topics', path)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            values = dict(_FALLBACK)
            values.update({k: getattr(mod, k) for k in _FALLBACK if hasattr(mod, k)})
            return values, path
    return dict(_FALLBACK), None


T, SOURCE = load()
