"""팀 공통 토픽 이름 불러오기.

원칙: 토픽 이름은 저장소의 team_interfaces/topics.py (B 담당) 상수를 쓴다.
컨테이너에 이미 'interfaces' 라는 ROS 패키지(ObjectsInfo 메시지)가 있어 이름이 겹치므로
팀 폴더 이름을 team_interfaces 로 바꾸기로 B와 합의했다.
team_interfaces 는 ROS 패키지가 아니어서 파이썬 경로에 없으므로 파일 경로로 직접 읽는다.

찾는 순서: team_interfaces/topics.py → interfaces/topics.py (B가 폴더 이름을 바꾸기 전까지 임시)
둘 다 없으면 CLAUDE.md 4절의 값을 임시로 쓰고 경고한다.
"""
import importlib.util
import os

_FALLBACK = dict(
    TOPIC_STOP_REQUEST='/arm/stop_request',
    TOPIC_LOAD_RESULT='/arm/load_result',
    TOPIC_CAR_STOPPED='/car/stopped',
    TOPIC_LOAD_ACK='/car/load_ack',
    TOPIC_SIGN='/car/sign',
    TOPIC_CROSSWALK='/car/crosswalk',
    TOPIC_TRAFFIC='/car/traffic',
    TOPIC_ARROW='/car/arrow',
    TOPIC_START_SWITCH='/start_switch',
    TOPIC_LED_CMD='/led_cmd',
    CAR_LOAD_TIMEOUT_SEC=90.0,
)


_FOLDERS = ('team_interfaces', 'interfaces')  # TODO: B가 이름을 바꾸면 'interfaces' 는 지운다


def _candidate_paths():
    roots = []
    env = os.environ.get('ROBOT_DELIVERY_ROOT')
    if env:
        roots.append(env)
    # colcon build --symlink-install 이면 realpath 가 저장소 안의 원본 파일을 가리킨다
    here = os.path.dirname(os.path.realpath(__file__))
    for _ in range(5):
        here = os.path.dirname(here)
        roots.append(here)
    for folder in _FOLDERS:
        for root in roots:
            yield os.path.join(root, folder, 'topics.py')


def load():
    """(값 dict, 사용한 파일 경로 또는 None) 반환."""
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
