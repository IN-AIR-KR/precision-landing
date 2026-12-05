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
./docker/sitl/container.sh test --speed 0 --output .run/docker-stationary-flight.jsonl
```

통신이 확인되기 전에는 비행 시험을 진행하지 않는다. `--network host`를 지정하는 것과
Docker Desktop의 해당 기능을 켜는 것은 별개다. 실행 스크립트는 검색 패킷을
localhost TCP 19999로 중계한다. Mac은 UDP 10317/10318, Docker는 11317/11318을
사용해 Docker Desktop의 포트 충돌을 피한다. 카메라·센서·모터 데이터는 Gazebo
Transport의 TCP 연결로 직접 전송된다. PX4와 DDS Agent 사이의 UDP는 Linux 내부 IP를 사용한다.
이 주소는 실행 시 자동으로 구한다. 별도의 `GZ_RELAY` 설정은 하지 않는다.

첫 기체 위치는 `1.0,0,0.3`, 타겟은 `1.5,0,0`이다. 초기 높이 0.3m는 패드와 기체의 충돌 형상이 겹치는 것을 피한다. 기존 좁은 화각 안에
타겟이 들어오는 곳에서 이륙하도록 하며, 카메라·검출·제어 설정은 기존 sim.yaml을 사용한다.
`PX4_GZ_MODEL_POSE=... ./docker/sitl/container.sh run`으로 기체 초기 위치를 바꿀 수 있다.

정지 타겟 시험 후 시뮬레이터와 PX4/ROS를 새로 시작하고 다음으로 이동 타겟을 시험한다.

```bash
./docker/sitl/container.sh test --speed 0.3 --output .run/docker-moving-flight.jsonl
```

로그는 `.run/{mac-gazebo,px4,ros}.log`, `.run/discovery-{mac,docker}.log` 및 `flight_logs/`에 저장된다.
Gazebo 안의 선택적인 3D 디버그 마커는 기본 비활성화한다. ROS HUD와 비행 기록은 활성화된다.
테스트 성공 기준은 스크립트의 `PASS: landing and automatic disarm`이다.
명령만 전송되거나 모드만 등록된 것은 착륙 성공으로 취급하지 않는다.

종료할 때 실행 터미널의 Ctrl+C로 각 프로세스를 끝내고
`./docker/sitl/container.sh stop`으로 컨테이너를 종료한다.
