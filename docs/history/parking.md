# AMR-PARKING · 1층 차량 물리 시험장

2026-12-16 기준. 바탕화면 AMR-PARKING에서 Docker Desktop의 gazebo-lab을 사용한다. 이전 4층 프로젝트는 archive-4F-20261216-171916에 보관했다. 기존 1층 배치를 유지해 A~J 10행 × 25면, 50대 점유, 200면 공석이다. 남서쪽 입구와 남동쪽 출구를 유지하고 경사로를 없앴다. bays.csv는 초기 좌표와 점유 상태, vehicles.csv는 차량마다 설계한 정적 질량 및 기준 무게중심이다. 위치 단위는 m, 질량은 kg, 차의 +X는 앞쪽, +Y는 왼쪽이다.

## 실행
- Start-Parking.cmd는 주행 모드, Full-Physics.cmd는 50대 모두 동적인 parking.sdf를 실행한다. 모드 전환 전 현재 월드를 종료하고 종료 처리가 끝날 때까지 기다린다.
- Drive-AMR.cmd를 월드가 없는 상태에서 열면 parking-drive.sdf와 수동 운전이 시작된다. F1-A02만 동적이며 나머지 49대는 차체와 지붕을 단순화한 정지 장애물이다. 주행 모드는 물리 계산 간격 2ms를 사용한다. build.py로 월드를 다시 만들면 build_drive.py도 실행한다. 기존 1ms 모드는 Start-Parking.cmd lite로 연다. 이미 주차장이 실행 중이면 현재 버전에 AMR을 추가한다. 전체 버전은 매우 느려 자동 직선 진입 시험에 시간 초과가 발생할 수 있다.
- Camera.cmd에서 0은 전체, 1은 통로, 2는 F1-A02, 3은 차량 밑, 4는 앞바퀴, 5와 6은 입구와 출구다.
- Windows가 원본이다. 실행 시 Start-Parking.cmd가 월드, 메시와 설정을 컨테이너 /root/parking-one에 덮어쓴다. ROS 2는 /clock과 /world/parking/control에 연결한다.

## 모델 가정과 한계
설명용 가상 예시다. 특정 차종의 시험값이나 도면에 맞춘 모델이 아니다. 실제 일치 정도는 확실하지 않은 사실이다. 실차 네 바퀴별 축중, 하부 스캔, 압력별 하중-변형 곡선 및 댐퍼 시험 자료로 재보정해야 한다.

- 같은 세단 외형과 기본 질량 1,550 kg을 사용했다. 차체 1,374 kg, 모서리당 허브·중간부·타이어 22+1+21 kg이다. 해시로 고정한 적재량 0~115 kg과 질량중심 편차를 적용했다. vehicles.csv는 관절 변위가 0일 때의 전체 질량중심이다. F1-A02는 무적재 기준차다.
- 바퀴마다 축 방향 회전관절과 수직 현가 및 타이어 압축 관절을 두었다. 총 13개 링크, 12개 관절이다. 자유 회전 원통이며 조향, 주차 브레이크, 타이어 횡슬립, 고무 접지면의 국부 변형은 미구현이다. 허브와 회전 원통 간 수직 변위를 통해 타이어의 등가 압축을 계산한다. 외경 자체는 고정이다.
- 앞/뒤 현가 강성은 30,500/25,500 N/m, 감쇠는 2,100/1,750 N·s/m다. 기준차 정하중에 맞춰 초기 압축을 설정했다. 타이어는 190,000 N/m 및 700 N·s/m다. 수직 모델과 타이어 강성의 참고 자료는 [MathWorks 현가장치 예제](https://www.mathworks.com/help/robust/gs/active-suspension-control-design.html)이며 관절 정의는 [SDFormat 1.10](https://sdformat.org/spec/1.10/joint)을 따랐다. 나머지 값은 설계 가정이다.
- 바닥판, 앞뒤 서브프레임, 보강재, 사이드실, 잭 패드, 하부 보호판, 연료탱크, 터널, 배기관 및 소음기 등을 단순 충돌 형상으로 근사했다. 실제 전 차종 하부를 대표하지 않는다. 영상에서 보이는 형상과 충돌 형상은 일부 다르다.

## 시험 결과
Gazebo Sim 8.16.0, DART, Python 3.12.3, 중력 9.80665 m/s², 계산 간격 1 ms. GUI 실행 시 CPU 렌더링에서 OGRE 재질 관련 예외 로그가 있었으며 실제 창에서 차량, 하부와 주차면을 확인했다.

| F1-A02 시험 | 중앙 경로 대표 높이 mm | 좌전륜 타이어 등가 압축 mm | 좌전륜 현가 압축 mm |
|---|---:|---:|---:|
| 정차 2.3초 | 180.13 | 21.90 | 123.76 |
| 아래로 1,500 N 추가 4.7초 | 164.33 | 24.18 | 137.45 |
| 추가 하중 제거 7.1초 | 180.01 | 21.92 | 123.86 |

bench.csv는 20 ms마다 기록했다. corridor_mm은 중앙 진입 경로의 지정된 하부 네 지점을 차체 자세로 변환한 높이 중 최솟값이다. 전체 하부 최저점과 다르다. 하중 시험은 차체 질량중심에 힘을 가한 시험이다. 이후 차체를 띄워 좌전륜에만 토크를 주었을 때 좌전륜과 우후륜 회전각을 비교했다. 인양 장치의 성능 시험은 아니다.

fleet.log는 전체 50대 1.1초 정차 시험이다. insertion.log에는 별도 경량 월드에서 높이 140 mm인 AMR이 F1-A02 아래에 진입하고 후진한 좌표가 있다. 장시간 안정성, 나머지 49대의 진입 여유와 실제 인양은 미검증이다.

## 재현
프로젝트 폴더에서 PowerShell로 실행한다. build.py는 컨테이너 안의 SDF, 메시와 CSV를 다시 만든다. 로컬 생성물을 변경하려면 재생성 결과를 검토한 후 복사한다. 주차장과 AMR을 한 번 이상 실행하여 관련 파일이 컨테이너에 있는 상태를 전제로 한다.

~~~powershell
docker.exe start gazebo-lab
foreach ($f in 'build.py','bench.py','fleet.py','validate.py','insertion.sh') { docker.exe cp $f gazebo-lab:/root/parking-one/ }
docker.exe exec -w /root/parking-one gazebo-lab bash -ec 'python3 build.py; python3 validate.py; gz sdf -k parking.sdf; gz sdf -k parking-lite.sdf; python3 bench.py'
docker.exe exec -w /root/parking-one -e GZ_PARTITION=fleetcheck -e GZ_SIM_RESOURCE_PATH=/root/parking-one gazebo-lab python3 fleet.py parking.sdf 1100
docker.exe exec -w /root/parking-one gazebo-lab bash insertion.sh
~~~
