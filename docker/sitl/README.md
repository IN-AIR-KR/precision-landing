# Mac Gazebo + ARM64 Linux SITL

Gazebo Harmonic은 Mac에서 Metal로 렌더링하고, PX4 SITL / ROS 2 Humble은
`linux/arm64` Ubuntu 22.04 컨테이너에서 실행한다. Jetson과 CPU 아키텍처는 같지만
이 이미지는 SITL용이다. JetPack의 CSI / NVIDIA 드라이버를 포함하지 않는다.

## 준비

- Mac에 Gazebo Harmonic (`brew install osrf/simulation/gz-harmonic`).
- Docker Desktop 실행. Settings → Resources → Network → **Enable host networking**을 켜고 Apply & restart.
- 현재 저장소의 서브모듈을 초기화한다 (`git submodule update --init --recursive`).
- `.deps/PX4-Autopilot`에 PX4 v1.16.0을 준비한다. 검증 커밋은
  `6ea3539157ca358c70a515878b77077af7d4611d`이다.
  기존 PX4를 사용하려면 Mac과 컨테이너에서 동일한 절대 경로로 접근할 수 있어야 한다.

```bash
mkdir -p .deps
git clone --branch v1.16.0 --depth 1 https://github.com/PX4/PX4-Autopilot.git .deps/PX4-Autopilot
git -C .deps/PX4-Autopilot submodule update --init --recursive --depth 1 \
  Tools/simulation/gz src/modules/mavlink/mavlink src/drivers/gps/devices \
  src/lib/events/libevents src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client \
  src/lib/heatshrink/heatshrink src/lib/crypto/monocypher
```

프로젝트 루트에서 다음 순서로 준비한다.

```bash
./docker/sitl/container.sh image
./docker/sitl/container.sh up
./docker/sitl/container.sh build
```

ROS 및 PX4 빌드는 Docker의 `pl-sitl-*` 볼륨에 보관한다. 소스와 `.run`,
`flight_logs`는 Mac과 공유한다. 컨테이너를 삭제해도 빌드 볼륨은 남는다.

## 실행

각각 다른 터미널에서 실행한다.

```bash
# Mac: 실제 프로젝트 ArUco 월드, Metal 카메라 렌더링
./docker/sitl/mac_gazebo.sh

# Docker: PX4 / ROS / DDS Agent. Gazebo를 중복 실행하지 않는다.
./docker/sitl/container.sh run

# Docker: 정지 타겟, 자동 이륙 → 정밀착륙 → 착지 및 자동 디스암 확인
./docker/sitl/container.sh test --speed 0 --takeoff-altitude 15 --require-marker-handover --output .run/docker-stationary-flight.jsonl
```

통신이 확인되기 전에는 비행 시험을 진행하지 않는다. `--network host`를 지정하는 것과
Docker Desktop의 해당 기능을 켜는 것은 별개다. 실행 스크립트는 검색 패킷을
localhost TCP 19999로 중계한다. Mac은 UDP 10317/10318, Docker는 11317/11318을
사용해 Docker Desktop의 포트 충돌을 피한다. 카메라·센서·모터 데이터는 Gazebo
Transport의 TCP 연결로 직접 전송된다. PX4와 DDS Agent 사이의 UDP는 Linux 내부 IP를 사용한다.
이 주소는 실행 시 자동으로 구한다. 별도의 `GZ_RELAY` 설정은 하지 않는다.

ROS의 `/clock`은 영상과 별도의 `clock_bridge` 프로세스가 전달한다.
카메라·CameraInfo·시뮬 위치는 depth 1, best-effort로 발행해 최신 상태를
사용하고, 느린 영상 구독자가 시뮬 시계 전달을 막지 않게 한다.
`enable_gazebo_viz:=false`이면 Gazebo로 되돌려 보내는 디버그 영상 브리지도
끄며, ROS HUD와 녹화는 유지한다. 비행 로그에는 `/clock`과 제어 상태의
`ros_time_ns`를 함께 기록해 촬영 시각과 수신 지연을 비교할 수 있다.
SITL 실행 스크립트는 해당 인스턴스의 `UXRCE_DDS_SYNCT=0`으로 설정한다.
PX4 HRT는 Gazebo 시계를 이미 따르므로, `sim.yaml`의
`control.target_estimation.px4_sample_clock: ros`로 촬영 시각과 같은 시간축의
샘플을 그대로 사용한다. Agent의 벽시계로 변환했다가 다시 시뮬 시각으로
환산하면 시뮬 속도가 변할 때 동기화가 풀려 관측이 쌓일 수 있다.
PX4를 수동 실행할 때도 이 두 설정을 함께 적용해야 한다.
실기체 프로필은 기본 `system` 처리를 사용하며 이 SITL 설정을 적용하지 않는다.

첫 기체 위치는 `1.0,0,0.3`, 타겟은 `1.5,0,0`이다. 초기 높이 0.3m는 패드와 기체의 충돌 형상이 겹치는 것을 피한다. 기존 좁은 화각 안에
타겟이 들어오는 곳에서 이륙하도록 하며, 카메라·검출·제어 설정은 기존 sim.yaml을 사용한다.
`PX4_GZ_MODEL_POSE=... ./docker/sitl/container.sh run`으로 기체 초기 위치를 바꿀 수 있다.

정지 타겟 시험 후 시뮬레이터와 PX4/ROS를 새로 시작하고 다음으로 이동 타겟을 시험한다.

```bash
./docker/sitl/container.sh test --speed 0.3 --output .run/docker-moving-flight.jsonl
```

15 m에서 하강 1 m/s, 타겟 10 km/h 조건을 시험하려면 `sim.yaml`의
`control.approach.descent_speed_mps: 1.0`을 확인하고 다음 명령을 사용한다.
PX4 착륙 감지는 지면 기준 수평 속도를 사용하므로 이번 SITL 인스턴스의
`LNDMC_XY_VEL_MAX`를 타겟 속도보다 높게 설정해야 한다. 아래 6 m/s는
저장소의 기존 이동 착륙 시험값이며 실기체 설정을 변경하지 않는다.

```bash
docker exec precision-landing-sitl bash -lc '"$PX4_DIR/build/px4_sitl_default/bin/px4-param" set LNDMC_XY_VEL_MAX 6.0'
./docker/sitl/container.sh test --speed 2.7777777778 --takeoff-altitude 15 \
  --rear-approach-distance 15 \
  --require-marker-handover --require-pad-landing \
  --output .run/docker-moving-10kmh-flight.jsonl
```

`--rear-approach-distance 15`는 이륙 전에 타겟을 드론 뒤쪽 15 m에 배치하고,
드론이 15 m에 올라 정밀착륙 모드를 활성화한 뒤 타겟을 +X 방향으로 움직인다.
드론은 월드 +X를 향해 시작해야 한다. 실제 상대 위치와 고도를 확인하며,
마커가 아직 화각 밖이어도 이동을 시작해 IDLE에서 진입·검출을 기다릴 수 있다.
이 옵션을 생략하면 기존처럼 타겟이 가까운 초기 위치에서 출발한다.

`--require-pad-landing`는 착지 판정 시 시뮬레이터의 실제 기체·타겟 위치를
비교해 중심 오차가 각 수평 축에서 0.5 m 미만인지, 실제 패드 속도가
명령 속도의 10% 또는 0.1 m/s 이내인지 확인한다.

로그는 `.run/{mac-gazebo,px4,ros}.log`, `.run/discovery-{mac,docker}.log` 및 `flight_logs/`에 저장된다.
Gazebo 안의 선택적인 3D 디버그 마커는 기본 비활성화한다. ROS HUD와 비행 기록은 활성화된다.
테스트 성공 기준은 스크립트의 `PASS: landing and automatic disarm`이다.
`--require-marker-handover`는 두 ID 동시 검출, 0과 1 사이의 가중치,
작은 마커 사용, 승인 전 작은 마커 입력 0회, 제어기의 `FINISHED`까지 추가 확인한다.
`--takeoff-altitude 15`는 PX4의 이륙 목표를 15 m로 설정하고, 로컬 고도 상승량이
목표의 0.1 m 이내이며 수직 속도가 0.3 m/s 미만일 때 정밀착륙을 시작한다.
마커는 큰 ID 35(90 cm)와 작은 ID 228(10 cm), 딕셔너리 `DICT_7X7_250`이다.
카메라는 긴 영상 축이 기체 전후 방향에 놓이도록 90도 회전된 프로젝트
`simulation/gz/models/x500_mono_cam_down`을 사용한다. `sim.yaml`의 optical→body
회전은 `[0,0,0,1]`이며, 640×360 영상 크기와 렌즈 화각 자체는 유지한다.
명령만 전송되거나 모드만 등록된 것은 착륙 성공으로 취급하지 않는다.

종료할 때 실행 터미널의 Ctrl+C로 각 프로세스를 끝내고
`./docker/sitl/container.sh stop`으로 컨테이너를 종료한다.
