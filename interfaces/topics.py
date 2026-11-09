# interfaces/topics.py  ← B만 수정 (바꾸려면 팀 합의)
# 로봇팔과 자동차가 주고받는 토픽(메시지 통로) 이름과 대기 시간을 한곳에 모은 파일.
# 다른 코드에서는 토픽 이름을 직접 쓰지 말고 여기 상수를 가져다 쓴다.
#   예) from interfaces.topics import TOPIC_STOP_REQUEST

ROS_DOMAIN_ID = 4  # 팀 고유 번호. 자동차·로봇팔 모두 같아야 서로 통신된다.

# ===== 로봇팔 → 자동차 =====
TOPIC_STOP_REQUEST = "/arm/stop_request"   # std_msgs/Empty  : 차 감지 → 정지 요청
TOPIC_LOAD_RESULT  = "/arm/load_result"    # std_msgs/String : "success" | "fail" (3회 모두 실패)

# ===== 자동차 → 로봇팔 =====
TOPIC_CAR_STOPPED  = "/car/stopped"        # std_msgs/Bool   : 완전히 정지하면 True
TOPIC_LOAD_ACK     = "/car/load_ack"       # std_msgs/String : 받은 결과를 그대로 되돌려 보냄

# ===== 자동차 내부 (D → C) =====
TOPIC_SIGN         = "/car/sign"           # std_msgs/String : "STRAIGHT" | "RIGHT" | "PARKING" | "STOP"
TOPIC_CROSSWALK    = "/car/crosswalk"      # std_msgs/Bool   : 빨간 네모 횡단보도 감지
TOPIC_TRAFFIC      = "/car/traffic"        # std_msgs/String : "RED" | "GREEN"
TOPIC_ARROW        = "/car/arrow"          # std_msgs/String : "LEFT" | "RIGHT"
TOPIC_START_SWITCH = "/start_switch"       # std_msgs/Empty  : 출발 스위치 눌림

# ===== 자동차 내부 (C → D, LED) =====
TOPIC_LED_CMD      = "/led_cmd"            # std_msgs/String : "TURN LEFT" | "TURN RIGHT" | "TURN OFF" | "PARKED" | "RESET"

# ===== 대기 시간 =====
CAR_LOAD_TIMEOUT_SEC = 90.0                # 결과가 안 오면 이 시간 뒤 출발 (실측 후 조정)
ACK_RETRY_SEC        = 1.0                 # 로봇팔: ACK 올 때까지 결과 재전송 간격
