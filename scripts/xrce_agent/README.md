# Jetson XRCE Agent 서비스

기존 실기체 launch나 수동 Agent를 종료해 UART 포트를 비운 뒤,
Jetson 로그인 계정에서 프로젝트 루트를 기준으로 실행합니다.

```bash
bash scripts/xrce_agent/install.sh
systemctl status precision-xrce-agent.service
journalctl -u precision-xrce-agent.service -f
```

설치 스크립트는 sudo로 서비스를 등록하고 즉시 시작합니다. Jetson이 부팅될
때도 자동 시작합니다. UART 경로, baud와 ROS 도메인은 소스 트리의
`src/pl_bringup/config/real.yaml`에서 읽습니다. 이 값을 바꾸면
`sudo systemctl restart precision-xrce-agent.service`로 적용합니다.

Agent가 시작된 상태에서 Pixhawk를 켜고 저널에서 `session established`를
확인한 뒤 `bash scripts/run_real.sh`로 ROS 노드를 실행합니다. ROS launch를
종료해도 Agent는 유지됩니다. 최초 XRCE 연결이 간헐적으로 실패하는 경우
Agent 저널과 PX4 DDS 클라이언트 상태를 확인합니다.

## 실기체 시간 기준

Agent와 카메라·검출·제어·녹화 노드는 같은 Jetson에서 실행합니다.
`real.launch.py`와 `camera_test.launch.py`는 `use_sim_time=false`,
`real.yaml`은 `px4_sample_clock: system`을 사용합니다. 카메라는 GStreamer
PTS에서 프레임 나이를 계산해 촬영 시각을 Jetson 시스템 시각으로 기록하고,
검출기는 그 원본 헤더를 보존합니다. PX4 샘플도 Agent의 같은 시스템 시각으로
변환한 뒤 촬영 시각에 맞는 기체 상태와 결합합니다.

실제 PX4에는 `UXRCE_DDS_SYNCT=1`이 필요합니다. QGC MAVLink Console에서
다음을 확인합니다. SITL의 `0` 설정을 실기체로 복사하지 않습니다.

```text
param show UXRCE_DDS_SYNCT
uxrce_dds_client status
```

값이 0이면 비행 전에 `param set UXRCE_DDS_SYNCT 1`로 변경하고 DDS 클라이언트를
재시작하거나 FC를 재부팅합니다. status의 `timesync converged: true`를 확인합니다.
Jetson은 비행 전에 NTP 동기화를 완료합니다 (`timedatectl status`).
실시간 ROS 모니터를 다른 컴퓨터에서 실행한다면 그 컴퓨터도 같은 NTP 기준을
사용합니다. 녹화 파일을 여는 웹뷰어는 기록된 비행 시각을 그대로 사용합니다.

제어 상태 `/pl/control/status`에는 `px4_sample_clock`, `ros_time_ns`,
`clock_ready`가 기록됩니다. `/pl/start_landing`은 시각이 맞는 최근 기체 상태가
없으면 활성화를 거부합니다. QGC에서 직접 모드에 들어가더라도 유효한 촬영 시각의
기체 상태가 확보되기 전에는 IDLE을 벗어나지 않습니다.
