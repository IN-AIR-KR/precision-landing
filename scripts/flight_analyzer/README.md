# Precision Landing Flight Analyzer

ARMS의 `SW/scripts/flight_analyzer`를 기반으로 한 ROS 2 착륙 로그 뷰어다.

## 녹화

ROS Humble 환경에서 rosbag CLI와 SQLite 플러그인을 설치하고 프로젝트를 빌드한다.

```bash
sudo apt install ros-humble-ros2bag ros-humble-rosbag2-storage-default-plugins
./scripts/build.sh real
./scripts/run_real.sh
```

실기체, SITL(`./scripts/run.sh`), HITL(Jetson의 `hitl_jetson.launch.py`)에서 녹화기는 기본으로 실행된다. PX4가 ARM 상태일 때 녹화를 시작하고 DISARM 때 bag을 마감한다. 녹화를 끄려면 `record:=false`를 지정한다. 다시 ARM하면 새 bag을 만든다. 이미 ARM 상태에서 녹화기를 시작하면 첫 PX4 상태 수신부터 기록한다. 녹화 중 런치를 종료해도 열린 bag을 마감한다.

녹화 파일은 저장소 루트의 `flight_logs/<날짜_시각>_<프로필>_<세션>/bag/`에 저장된다. 다른 경로에 저장하려면 런치에 `log_dir:=/path/to/flight_logs`를 전달한다. 스택을 이미 실행했다면 같은 ROS 환경과 Domain ID에서 `ros2 run pl_logging flight_recorder`로 ARM 상태를 감시하는 녹화기를 별도로 띄울 수 있다.

기록 항목은 착륙 FSM, ArUco 검출 상태, 상대 및 월드 타겟 포즈, 모니터 상태, PX4 기체 상태·자세·위치·GPS·배터리·착지 상태와 노출된 제어 명령 및 응답이다. 유일한 영상 토픽은 viz의 `/pl/monitor/image/compressed`다.

## 다시 보기

Jetson의 기록 디렉터리를 통째로 노트북의 `flight_logs/`에 복사할 수 있다. 뷰어 실행에는 ROS가 필요 없다.
뷰어는 기존 bag의 `/camera/camera_info`, `/target_pose`, `/target_pose_world`도 새 `/pl` 경로로 읽는다.

```bash
python3 -m venv /tmp/pl-viewer
source /tmp/pl-viewer/bin/activate
python -m pip install -r scripts/flight_analyzer/requirements.txt
python scripts/flight_analyzer/app.py
```

브라우저에서 <http://127.0.0.1:5050/>을 열면 최신 기록을 불러온다. 영상 재생, 시간 탐색, 그래프 커서 따라가기와 토픽 필드 패널 추가를 지원한다. 그래프 라이브러리 uPlot은 브라우저에서 CDN으로 불러온다.

3D 뷰의 `카메라 시야`는 기록된 CameraInfo의 해상도·내부 파라미터·렌즈 왜곡으로
구한 네 모서리 광선을 반투명 사각뿔로 표시한다. 기체 자세와 광학 좌표계→기체 FRD
장착 변환을 적용하므로 재생 중 기체가 기울면 시야도 함께 기울어진다.
장착값은 기록된 `/pl/monitor/status`의 `camera_extrinsic`, 저장된 `real.yaml` 순으로
읽는다. 이전 로그에 둘 다 없으면 기존 하방 장착을 가정하고 화면에 명시한다.
CameraInfo 또는 기체 자세가 없으면 시야를 표시하지 않는다.
표시 범위는 ARM 높이 기준 평면 또는 광선 길이 100m까지이며 실제 지형·가림·검출 가능
거리를 의미하지 않는다. 체크박스로 시야를 켜고 끌 수 있다.

시뮬 카메라는 RH-66 렌즈 후보의 수평 124°·수직 95°를 핀홀 모델로 근사한다.
실제 렌즈의 대각 160°와 왜곡은 재현하지 않으며, IMX477에서의 실측 캘리브레이션과
구분해야 한다. 시뮬은 640×360, 60Hz이며 기존 세로 장착을 유지하므로 넓은 축이
기체 전후 방향이다. 새 로그의 CameraInfo로 자동 반영하고, 과거 로그는 당시
기록된 화각을 표시한다.

```bash
node --test scripts/flight_analyzer/test_scene_camera.mjs scripts/flight_analyzer/test_landing_pad.mjs
uv run --directory scripts/flight_analyzer python -m unittest discover -p 'test_*.py'
```

3D 뷰 아래 `착륙 위치`는 마커를 위에서 본 이미지에 기체 중심의 착륙점을 표시한다.
PX4 `landed` 전환을 사용하되 ARM 중 초기 접지 신호 변화는 제외한다. 시뮬은 같은
source stamp의 드론·마커 실제 위치를 마커 좌표계로 변환하고, 실기체는 최근 0.2초
이내의 기록된 KF 위치·자세와 기체 위치가 있을 때만 추정치를 표시한다. 추정치는
실제 오차와 구분해서 표기하며, 필요한 기록이 없으면 점을 만들지 않는다.
ID35/228 이중 마커의 저장된 규격을 우선 사용한다. 규격 미기록 로그는 90/10cm를
`기본 규격`으로 명시하고, 마커 ID가 다르면 해당 이미지 대신 좌표만 표시한다.

왼쪽 기록 목록은 비행 폴더의 `flight_metadata.json`에 기록된 시험 유형으로 **MOVING** 또는 **STATIC**을 표시한다. 같은 파일의 제어기 설정으로 **PID**, **PAMPC**, **Chao MPC**를 표시한다. 해당 필드가 없는 기록에는 그 태그를 표시하지 않는다.

속도와 출발 고도 태그는 소수 둘째 자리까지 표시한다. 출발 고도는
`flight_metadata.json`의 `start_altitude_m`만 사용하며, 목록 조회 시 rosbag을
열거나 고도를 추정하지 않는다. 이전 시험 메타데이터의 `height_above_target_m`,
`takeoff_altitude_m`도 지원한다. 값이 없는 기록은 고도 태그를 표시하지 않는다.

시뮬 시험은 지정한 출발 고도와 기준(`start_altitude_reference`: `target` 또는
`takeoff`)을 기록한다. 예를 들어 지붕 위 5 m는 `start_altitude_m: 5.0`,
`start_altitude_reference: target`이며 PX4의 이륙 상승량과 구분한다.
실기체는 녹화 중 정밀착륙 모드 첫 진입 시 ARM 기준 로컬 상승량을 기록하고
기준을 `arm`, 출처를 `recorded`로 저장한다. ARM 기준 상태가 없거나 고도 추정기가
리셋되어 비교할 수 없으면 값을 만들어 넣지 않는다.

별도 로그 폴더나 단일 bag 디렉터리는 `--log-dir`로 열 수 있다. PX4 메시지 필드를 볼 때는 기록과 같은 `px4_msgs` 서브모듈을 초기화하거나 `--px4-msg-dir /path/to/px4_msgs/msg`를 지정한다. HUD와 모니터 상태 그래프는 표준 ROS 메시지를 사용한다.

영상 옆 **MP4 저장**을 누르면 선택한 기록의 전체 HUD 영상을 다운로드한다.
기록된 프레임 간격을 유지하며, 뷰어 실행 컴퓨터에 FFmpeg(libx264)가 필요하다.
macOS에서는 `brew install ffmpeg`, Ubuntu에서는 `sudo apt install ffmpeg`로 설치할 수 있다.

`Video + Graphs`의 영상 아래 3D 뷰에서 드론 궤적, 드론이 추정한 마커, 시뮬레이터의 실제 마커를 같은 시간축으로 볼 수 있다.
마우스 드래그로 회전하고 휠로 확대한다. **보기 중심**의 **원점**은 ARM 위치를 (0, 0, 0)으로 표시하고,
**드론 따라가기**는 드론 위치를 따라간다. 영상이 없는 기록도 3D 재생과 탐색이 가능하다.
ARM 전환 이후부터 녹화된 로그에서는 첫 유효 드론 위치를 원점으로 쓴다.

SITL 및 HITL에서 Gazebo가 제공하는 마커와 드론의 실제 위치를 bag에 기록한다. 뷰어는 첫 공통
드론 위치 샘플로 Gazebo ENU 원점을 PX4 로컬 원점에 맞춘다. 실제 마커 위치가 기록된 bag에만
실제 마커가 표시된다.

`Marker relative to drone` 그래프는 기체 기준 FRD 좌표에서 ArUco 측정값과
`/pl/control/status`에 기록된 KF 값을 비교한다. KF 점선은 컨트롤러가 수평
속도 명령에 사용한 최신 타겟 추정값을 같은 제어 주기의 기체 자세로 변환해
기록한 값이다. 이 필드가 없는 기존 bag에서는 ArUco 측정값만 표시된다.

시뮬레이션 기록에 /pl/sim/marker_pose와 /pl/sim/vehicle_pose가 있으면,
Marker relative to drone에 GT Forward / Right / Down을 얇은 실선으로 표시한다.
같은 원본 timestamp의 Gazebo 위치·자세를 사용해 기체 원점 기준 FRD로
계산한다. 기존 GT 토픽을 활용하므로 추가 녹화 토픽은 필요하지 않다.
