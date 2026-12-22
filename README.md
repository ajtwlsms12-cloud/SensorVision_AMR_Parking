# AMR Parking · Ubuntu 24.04

Gazebo Harmonic과 ROS 2 Jazzy로 저상 AMR의 차량 운반을 시험한다. 기존 gazebo-lab 컨테이너에서 확인했다. 프로젝트는 Bash, Python 3, Tkinter, Gazebo Python 바인딩, ros_gz_bridge, X11 화면 연결을 사용한다. Windows 전용 실행 도구는 필요 없다.

## 실행

호스트 터미널에서 이미 실행 중인 컨테이너에 들어간다. 꺼져 있으면 먼저 `docker start gazebo-lab`을 실행한다.

```bash
docker exec -it -w /opt/amr-parking gazebo-lab bash
```

Ubuntu 안에서 아래 명령을 실행한다. 터미널을 열어 두고 Gazebo가 표시되면 **AMR 01 | Ubuntu** 창을 클릭한다.

```bash
bash start.sh
```

| 명령 | 동적 차량 | 물리 계산 간격 |
|---|---|---|
| bash start.sh drive (기본) | F1-A02, 나머지 49대는 단순화한 고정 차량 | 2 ms |
| bash start.sh lite | F1-A02, 나머지 49대는 상세 고정 차량 | 1 ms |
| bash start.sh full | 50대 전부, 실행 속도가 느릴 수 있음 | 1 ms |

모드를 바꿀 때는 Gazebo 창을 먼저 닫는다. Gazebo를 닫으면 조종 창과 ROS 브리지도 종료된다. Esc로 조종 창만 닫았다면 같은 폴더에서 `python3 scripts/keyboard.py`로 다시 연다.

## 운전

- 방향키로 전후진·회전한다. Space로 정지하고 C로 현재 AMR을 다시 본다. 정지 명령 이후 감속 거리가 있다.
- 출발 위치에서 A를 누른 채 READY가 되면 놓는다. 정지 후 I로 올리고 CARRY가 되면 후진한다. 주차 칸에서 완전히 나온 뒤 회전한다. 정지한 뒤 K로 내리고 리프트가 0 mm가 되면 직선으로 빠져나온다.
- A는 시뮬레이터 좌표를 이용한 직선 정렬 보조다. 카메라 인식이나 장애물 회피는 구현되지 않았다. 차체와 리프트는 시뮬레이션 모델이며 실제 장비의 하중 성능을 보증하지 않는다.
- 다른 터미널에서 `python3 scripts/control.py status`로 위치를 읽고 `python3 scripts/camera.py 0`으로 전체 주차장을 볼 수 있다. ROS 명령은 `source /opt/ros/jazzy/setup.bash` 후 사용한다.

## 파일 위치

| 경로 | 내용 |
|---|---|
| worlds/ | 1층 250면 주차장 SDF 3종과 OBJ, MTL |
| models/low_amr/ | AMR 물리 모델과 외형 |
| config/ | Gazebo 화면 설정 |
| data/ | 주차 칸과 차량 제원 CSV |
| scripts/ | 모델 생성, 실행 준비, 조종, 카메라 |
| tests/ | 배치·인양·진입·물리 시험 |
| results/ | 시험 결과와 로그. previous/는 이전 결과 |
| docs/ | 화면 이미지와 과거 작업 기록. history/의 예전 경로는 참고용 |
| archive/ | 바탕화면 보관본에만 있는 정리 전 원본과 과거 백업 |

## 확인 및 재생성

```bash
python3 tests/validate.py
python3 tests/verify_lift.py
```

두 번째 시험은 별도 Gazebo 공간에서 실행되고 results/server.log와 results/driver.log를 갱신한다. 추가 시험은 `python3 tests/bench.py`, `python3 tests/fleet.py worlds/parking.sdf 100`, `bash tests/insertion.sh`로 실행한다.

아래 명령은 생성된 월드, 모델, CSV를 덮어쓴다. 수작업 수정이 있다면 먼저 별도 보관한다.

```bash
python3 scripts/build.py
python3 scripts/build_drive.py
python3 scripts/build_amr.py
python3 tests/validate.py
```

## Docker 공유 폴더

현재 gazebo-lab은 호스트의 `C:\Users\User\Desktop\AMR-PARKING`을 Ubuntu의 `/opt/amr-parking`에 읽기·쓰기 가능한 bind mount로 연결한다. 양쪽에서 같은 파일을 사용한다. 저장·이름 변경·삭제가 모두 반영되므로 중요한 작업은 별도 위치에 백업한다. 실행 중인 Gazebo의 모델 변경은 시뮬레이션을 다시 시작해야 보일 수 있다.

컨테이너를 정지했다가 다시 시작해도 연결은 유지된다. 컨테이너를 삭제하고 새로 만들 경우 기존 그래픽·장치 옵션과 함께 아래 옵션을 docker run에 다시 지정한다.

```powershell
--mount "type=bind,source=C:\Users\User\Desktop\AMR-PARKING,target=/opt/amr-parking" --workdir /opt/amr-parking
```

전환 전 컨테이너 gazebo-lab-before-bind-4be53abd322d는 정지 상태로 보관한다. 이전 컨테이너의 프로젝트 사본은 공유되지 않는다. 전환 직전 양쪽 실행 로그는 archive/before-bind-4be53abd322d/에 보존했다.
