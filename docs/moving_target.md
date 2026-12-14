# 움직이는 ArUco 타겟 (Moving Target)

정적인 ArUco 마커 대신, 평평한 패드 위에 더 큰 마커를 올려두고, 시뮬레이션이 실행 중일 때 명령어로 속도를 넣어줘야만 움직이게 만든 구성입니다. "자동차"가 아니어도 되고, 핵심은 마커가 월드 좌표계에서 이동할 수 있다는 점입니다.

## 왜 이런 구조인가 (히스토리)

처음에는 PX4 공식 `MovingPlatformController` 플러그인(배/트럭 갑판 이착륙 데모용, 힘(wrench)으로 중력을 상쇄해서 특정 높이에 "띄워놓는" 방식)을 재사용했습니다. 두 가지 문제가 있었습니다:

1. **드론과 겹쳐서 스폰됨**: 플랫폼과 드론이 둘 다 월드 원점(0,0,0) 근처에서 스폰되면서 물리적으로 겹쳐(interpenetration) ODE가 다리처럼 늘어진 이상한 형태를 만들어냈습니다.
2. **공중에 떠 있는 느낌**: `MovingPlatformController`는 바닥과 접촉하는 게 아니라 PD 제어로 특정 높이를 "유지"하는 방식이라, 바닥과 패드 사이에 뜬 간격이 보이고, 시작하자마자(환경변수로 설정한) 속도로 바로 움직이기 시작했습니다. 실행 중에 속도를 바꾸거나 멈추는 것도 안 됐습니다(설정은 시작 시점에 한 번 고정).

그래서 지금은 **Gazebo 표준 `VelocityControl` 플러그인**으로 바꿨습니다. 커스텀 PX4 플러그인이 전혀 필요 없고, 동작이 훨씬 단순/직관적입니다.

## 구성 요소

### 모델: [`simulation/gz/models/aruco_moving_target`](../simulation/gz/models/aruco_moving_target)

- `marker_link` 하나짜리 단순 모델. 1.5 x 1.5 x 0.1m 평평한 패드, 질량 50kg, 중력/바닥 접촉 정상 작동 (물리적으로 바닥에 그냥 놓여 있는 상자입니다. 뜨는 게 아닙니다).
- 패드 위에 큰 ID 35(**0.90 m**)와 중앙의 작은 ID 228(**0.10 m**)을 넣은 `DICT_7X7_250` 마커가 붙어 있습니다. 흰 여백이 양쪽에 0.10 m씩 있어 텍스처 평면은 **1.10 × 1.10 m**입니다. 검출기의 `marker_size`와 `small_marker_size`는 흰 여백을 제외한 검은 외곽 기준입니다.
- `gz-sim-velocity-control-system` (`gz::sim::systems::VelocityControl`) 플러그인이 붙어 있습니다. 이건 Gazebo에 기본 내장된 플러그인이라 별도 빌드가 필요 없습니다.
  - **커맨드를 아무것도 안 보내면 속도 0, 즉 가만히 있습니다.** (처음 준비 상태 = 정지)
  - 실행 중 아무 때나 아래 명령으로 속도를 바꿀 수 있습니다:
    ```bash
    # 동쪽으로 1 m/s
    gz topic -t "/model/aruco_moving_target/cmd_vel" -m gz.msgs.Twist -p "linear: {x: 1.0}"

    # 대각선으로
    gz topic -t "/model/aruco_moving_target/cmd_vel" -m gz.msgs.Twist -p "linear: {x: 0.7, y: 0.7}"

    # 제자리 회전까지 테스트하고 싶다면 (yaw 추적 확인용)
    gz topic -t "/model/aruco_moving_target/cmd_vel" -m gz.msgs.Twist -p "linear: {x: 0.5}, angular: {z: 0.2}"

    # 정지
    gz topic -t "/model/aruco_moving_target/cmd_vel" -m gz.msgs.Twist -p "linear: {x: 0, y: 0}"
    ```
  - 속도는 world frame(ENU) 기준입니다.

### 월드: `simulation/gz/worlds/aruco_moving.sdf`

- `aruco_moving_target`을 원점에서 월드 +X 방향으로 1.5 m 떨어진 곳에 배치합니다. 기체는 원점에서 이륙합니다. 패드는 기체 이륙과 정밀착륙 모드 활성화 및 마커 재검출을 확인할 때까지 정지합니다.
- `scripts/run.sh`는 저장소에 있는 월드 파일을 직접 사용합니다.
- 모델(텍스처 포함)은 `precision-landing` 저장소 안에 두고 `GZ_SIM_RESOURCE_PATH`로 참조합니다.

## 실행 방법

이 컴퓨터에서는 `./scripts/run.sh`로 전체 실행하고, `./scripts/move_target.sh 0.3`으로 패드를 움직일 수 있습니다. [로컬 실행 안내](run_local.md)를 참고하세요. 아래 수동 명령은 월드 파일을 PX4의 `Tools/simulation/gz/worlds/`에 먼저 복사한 경우에 사용합니다.

```bash
# PX4-Autopilot 디렉터리에서
GZ_SIM_RESOURCE_PATH=/path/to/precision-landing/simulation/gz/models:$GZ_SIM_RESOURCE_PATH \
PX4_GZ_WORLD=aruco_moving \
make px4_sitl gz_x500_mono_cam_down
```

시뮬레이션이 뜨면 패드는 가만히 있습니다. 이륙하고 Precision Land 모드를 활성화한 뒤, 다른 터미널에서 `gz topic` 명령으로 패드를 움직이세요.

Gazebo와 PX4를 별도로 실행할 때는 [README의 스택 분리 실행](../README.md#62-gazebopx4ros-스택-분리-실행)을 따릅니다. ROS 스택은 `ros2 launch pl_bringup sim.launch.py world:=aruco_moving`으로 실행합니다.

## 타겟 추정과 추종

- `/pl/target_observation`의 마커 관측을 카메라 장착 변환과 기체 pose로 NED 월드 좌표로 변환합니다.
- Kalman 필터로 타겟 위치·속도를 추정하고, 제어 주기마다 예측합니다.
- PID 제어기는 `ALIGN`에서 고도를 유지하며 타겟을 추종하고, 위치 오차와 상대 속도가 허용 범위에 들면 `APPROACH`에서 하강합니다.
- 수평 속도 명령에 추정 타겟 속도를 feedforward로 더합니다. 상태 전이와 제어식은 [README](../README.md#4-착륙-fsm)를 참고하세요.

## 파라미터 튜닝

카메라는 진행 방향으로 긴 화각을 확보하도록 기존 하방 장착에서 90도 회전했습니다.
영상은 그대로 640×360이며, 광학 X축(영상 오른쪽)은 기체 뒤쪽, 영상 위쪽은 기체
오른쪽을 향합니다. optical→body FRD quaternion은 `[w,x,y,z]=[0,0,0,1]`입니다.
프로젝트의 `x500_mono_cam_down` 모델을 PX4가 직접 생성하도록 모델 경로도 프로젝트
폴더로 지정합니다. PX4 체크아웃의 모델 파일은 수정하지 않습니다.
현재 카메라 설정에서 전후 화각은 약 50.4도, 좌우 화각은 약 29.7도입니다.
실기체 `real.yaml`도 같은 회전이므로 실제 카메라를 기체 위에서 볼 때 기존 방향에서
시계 방향 90도 돌린 장착에 대응합니다. 카메라 위치와 내부 보정값은 유지합니다.

- 수평 추종 게인은 실기체 `real.yaml`과 시뮬 `sim.yaml`의 `control.horizontal_tracking.pitch` / `.roll`에서 각각 `p_gain`, `i_gain`, `d_gain`으로 설정합니다. 기체 전후방은 pitch, 좌우방은 roll이며, 현재 yaw로 NED 오차를 수평 기체축에 투영해 게인을 적용한 뒤 NED 속도 명령으로 복원합니다. PX4 내부 자세 제어기 게인이 아닙니다. I항은 dt와 기존 anti-windup을 유지하며, 적분 상태는 NED에 보관해 yaw 변화만으로 명령 방향이 돌아가지 않게 합니다.
- ALIGN에서는 위치 오차와 타겟 대비 상대 속도 허용값, 총 기울기 `max_tilt_deg: 15.0`을
  `stable_duration_s: 0.8` 동안 연속 만족해야 하강합니다. 조건 이탈, 모드 재진입,
  0.2초 초과 제어 콜백 공백 시 안정 시간은 초기화됩니다. 설정은 `control.align`에 둡니다.
- 위치·속도 추정의 노이즈 값과 마커 유실 허용 시간은 `control.target_estimation`에서 설정합니다.

마커 추정은 `[px, py, pz, vx, vy, vz]` 상태를 유지하는 Delayed KF입니다.
`history_s: 2.0` 이내의 위치·자세를 촬영 시각에 선형 보간/SLERP하여 마커를
NED로 변환합니다. 기체 상태가 아직 도착하지 않은 프레임은 보간 구간이 생길
때까지 대기하며, 이력 밖 측정과 0.2초 초과 기체 상태 공백은 사용하지 않습니다.
측정 시각의 KF 상태를 보정하고 이후 예측과 후속 측정을 순서대로 재처리합니다.
노이즈 설정과 기존 이산 가속도 노이즈 모델은 유지하며, 공분산 갱신은 Joseph
형식을 사용합니다. 모드 재진입 시 KF를 초기화하고 로컬 좌표/자세 리셋이나
시계 역행 시 과거 이력을 비웁니다.

PX4 DDS의 `timestamp_sample`은 Agent 시스템 시각입니다. 실기체에서는 카메라와
Agent/제어기의 시스템 시각이 맞아야 하며, 분리된 PC라면 시계 동기화가 필요합니다.
시뮬에서는 시스템 시각과 ROS `/clock` 이력을 보간해 공통 시간축으로 변환합니다.
CSI 입력은 발행 시각 대신 GStreamer PTS를 사용합니다. PTS와 센서 실제 노출
시점 사이의 기종별 오프셋은 Jetson에서 별도 확인해야 합니다.

`/pl/target_pose_world`는 검출 직후 값 대신 매 제어 주기의 현재 시각 KF 위치를
발행합니다. `/pl/control/status`에는 `estimator`, `kf_velocity_ned_mps`,
`kf_innovation_m`, `measurement_age_s`, 승인/폐기/대기 관측 수를 기록합니다.

비교 실험은 `control.target_estimation.delayed_update: false`로 설정합니다.
이 경우에도 촬영 시각 좌표 변환·관측 대기·현재 추정치 발행·노이즈·PID는
유지하지만, 과거로 돌아가지 않고 처리 시점의 일반 KF 상태에 보정합니다.
로그의 `estimator`는 `capture_time_kf`이며 기본 `true`는 `delayed_kf`입니다.
별도 프로필을 `container.sh run config:=/absolute/path/to/profile.yaml`로
전달하고 실제 실행 파라미터의 `target_delayed_update`를 확인할 수 있습니다.
- 마커 크기를 바꾸면 텍스처의 흰 여백까지 고려한 모델 평면 크기와 검출기의 두 마커 크기를 함께 맞춥니다. 기본 텍스처는 `python3 scripts/generate_nested_marker.py`로 다시 생성할 수 있습니다.

## 알려진 한계

- `VelocityControl`은 **명령으로 넣은 선속도/각속도**만큼만 움직입니다. 경로 추종이나 자동 가속/감속 같은 건 없고, 사람이 `gz topic`으로 직접 넣어줘야 합니다 (원하면 셸 스크립트나 ROS2 노드로 주기적으로 publish해서 자동화할 수 있습니다).
- PID 제어기의 `IDLE`은 현재 위치를 유지하며 마커 검출을 기다립니다. 마커를 카메라 시야 안에 배치해야 합니다.
- 실제 자동차 모델을 쓰고 싶다면 `marker_link`를 원하는 차량 메시로 바꾸고, 그 위에 `aruco_tag_visual`만 유지하면 됩니다. `VelocityControl` 플러그인은 모델 전체에 적용되므로 링크 구조를 바꿔도 그대로 동작합니다.
