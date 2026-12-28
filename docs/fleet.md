# 250칸 주차장 순환 주행

기존 Gazebo를 종료하고 gazebo-lab 컨테이너의 /opt/amr-parking에서 실행한다.

```bash
bash start.sh fleet
```

시뮬레이션 시간이 흐르고 LiDAR 데이터가 들어오면 15대가 출발한다. 기존 주차장 1층의 250칸과 차 50대를 유지한다. 다섯 통로와 양 끝 연결 통로로 이루어진 598.7 m 단방향 경로를 따라간다. 북쪽 통로는 두 방향으로 나누고 서쪽 외곽으로 돌아오므로 경로가 교차하지 않는다.

## 관제 창

- 지도에서 로봇을 클릭하거나 아래 01~15 버튼을 누른다. 선택한 로봇의 실제 시뮬레이션 카메라와 전방 180도 LiDAR가 오른쪽에 표시된다. 레이더 모양의 눈금 간격은 2 m이고 표시 반경은 8 m다. Forward는 전방 주행 폭 안에서 가장 가까운 물체까지의 종방향 거리다.
- DRIVE는 직진, TURN은 회전, WAIT는 데이터 대기, BLOCKED는 장애물 정지다. 장애물이 사라지면 주행을 재개한다. 막힌 구간을 우회하지 않는다.
- 관제 창에서 Space 또는 Pause all로 주행 명령을 멈춘다. Resume all로 재개한다. Gazebo 물리 시간은 계속 흐른다. Gazebo 창을 닫으면 종료된다.
- 카메라는 160×90 RGB 1 Hz, LiDAR는 121개 방향 3 Hz로 설정했다. 시뮬레이션 시간 기준이다. 소프트웨어 렌더링 환경에서는 실제 갱신이 더 느릴 수 있다.

## 구현 범위

이 모드는 축 담당 AMR 15대의 빈 차체 주행 시험이다. 롤러는 접힌 상태로 고정하고 구동륜과 충돌 형상은 유지한다. 위치와 방향은 Gazebo에서 읽고 LiDAR로 전방 장애물을 확인한다. 카메라는 모니터링용이다. 별도의 ROS 2 SLAM이나 영상 인식은 수행하지 않는다. 두 대가 한 차량을 드는 시험은 [twin 모드](twin.md)에서 실행한다.

Gazebo Transport 토픽은 예를 들어 `/fleet/amr_01/scan`, `/fleet/amr_01/camera/image`, `/fleet/amr_01/cmd_vel`, `/fleet/amr_01/odom`이다. 01부터 15까지 같은 형식이다.

## 검증

```bash
source /opt/ros/jazzy/setup.bash
python3 tests/fleet_cases.py
python3 tests/verify_fleet.py --display
python3 tests/verify_fleet.py --obstacle
```

첫 시험은 가속도를 제한한 운동 모델로 한 바퀴를 계산한다. 두 번째는 전체 Gazebo 월드에서 15대의 이동과 30개 센서 데이터, 관제 화면과 정지 명령을 확인한다. 세 번째는 첫 로봇 앞에 장애물을 놓고 정지 및 다른 로봇의 코너 통과를 확인한다.
