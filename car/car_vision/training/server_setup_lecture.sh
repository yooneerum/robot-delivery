#!/usr/bin/env bash
# 학습 서버에 강의 방식(D30 p10)대로 학습 도구 설치 (D 성완)
#   강의 코드: github.com/intclecture/assignment_ros 의 02_yolov5_finetune_cuda 브랜치
#   설치 위치: ~/training/lecture/ 안에만 (서버의 다른 사람·프로그램에 영향 없음)
# 사용: bash server_setup_lecture.sh   (로그: ~/training/lecture/setup.log)
set -e
mkdir -p ~/training/lecture && cd ~/training/lecture

# 1) 강의 코드 내려받기 + 압축 풀기
curl -sL -o code.zip https://github.com/intclecture/assignment_ros/archive/refs/heads/02_yolov5_finetune_cuda.zip
unzip -q -o code.zip
CODE=~/training/lecture/assignment_ros-02_yolov5_finetune_cuda

# 2) 따로 쓰는 설치 공간(venv) 만들기
python3 -m venv .venv_cuda
source .venv_cuda/bin/activate
pip install --upgrade pip

# 3) 강의의 requirements_cuda.txt 설치. 단 ROS 빌드 도구 4줄(colcon, rosdep 등)은 학습에 안 쓰므로 뺌
grep -v -E "^(colcon-common-extensions|rosdep|rosinstall_generator|vcstool)" $CODE/requirements_cuda.txt > req_train.txt
pip install -r req_train.txt
pip install "setuptools>=65.5.1,<81"   # 강의 코드가 쓰는 pkg_resources가 setuptools 81부터 빠짐 (11-09 확인)
pip install "numpy>=2,<2.3"            # 강의 코드가 쓰는 np.trapz가 최신 numpy에서 빠짐 (11-10 확인)
yolo settings sync=False >/dev/null 2>&1 || true   # 사용 통계 인터넷 전송 끄기 (보안)

# 4) GPU 1번이 보이는지 확인
CUDA_VISIBLE_DEVICES=1 python -c "import torch; print('torch', torch.__version__, '| GPU:', torch.cuda.is_available(), torch.cuda.get_device_name(0))"
echo SETUP_DONE
