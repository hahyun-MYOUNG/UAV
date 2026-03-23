# UAV Control Research

PX4 Gazebo UAV 연구를 위한 **APF-only / MPC-only / Hybrid(APF-MPC)** 비교 실험용 ROS 2 Jazzy 패키지 구조이다.

## 파일 트리

```text
.
├── README.md
├── launch
│   ├── apf_only.launch.py
│   ├── hybrid.launch.py
│   └── mpc_only.launch.py
├── resource
│   └── uav_control_research
├── test
│   └── test_controllers.py
└── uav_control_research
    ├── package.xml
    ├── setup.cfg
    ├── setup.py
    └── uav_control_research
        ├── __init__.py
        ├── apf_controller.py
        ├── apf_controller_node.py
        ├── common.py
        ├── hybrid_supervisor.py
        ├── hybrid_supervisor_node.py
        ├── interfaces.py
        ├── mpc_controller.py
        ├── mpc_controller_node.py
        └── ros_nodes.py
```

## 설계 포인트

- `interfaces.py`에서 공통 입력/출력 인터페이스를 정의해 APF, MPC, Hybrid 비교 실험의 입력 조건을 통일한다.
- `apf_controller.py`, `mpc_controller.py`, `hybrid_supervisor.py`를 분리해 제어기와 전환 로직을 한 파일에 섞지 않는다.
- `HybridSupervisor`는 다음 원칙을 직접 반영한다.
  - 기본 제어기는 APF
  - 장애물 위험 감지선 4 m 이내에서 MPC feasible + CPU 여유 시 MPC 전환
  - CPU 90% 초과 시 Fail-safe로 APF 유지
  - 충돌 한계선 1 m 이내에서는 MPC 기반 최후 방어 수행
- `launch/` 아래에서 APF-only, MPC-only, Hybrid 실험을 각각 독립 실행할 수 있다.

## 토픽 인터페이스

### 입력
- `/lidar/sectors` : `std_msgs/msg/Float32MultiArray`
- `/vehicle/pose` : `geometry_msgs/msg/PoseStamped`
- `/vehicle/odom` : `nav_msgs/msg/Odometry`
- `/system/diagnostics` : `diagnostic_msgs/msg/DiagnosticArray` (`cpu_usage` key 사용)

### 출력
- `/control/cmd_vel` : `geometry_msgs/msg/TwistStamped`
- `/control/debug` : `std_msgs/msg/Float32MultiArray`
  - `[vx, vy, vz, min_distance, cpu_usage]`

## 실행 예시

```bash
colcon build --packages-select uav_control_research
source install/setup.bash
ros2 launch uav_control_research apf_only.launch.py
ros2 launch uav_control_research mpc_only.launch.py
ros2 launch uav_control_research hybrid.launch.py
```

## 실험 비교 지표 연결 방법

- **연산 부하**: `/system/diagnostics`의 CPU usage와 `/control/debug` 로그를 bag으로 저장해 모드별 평균/최대 CPU를 비교한다.
- **장애물 회피율**: 충돌 여부, 목표 도달 여부, 최소 장애물 거리(`min_distance`)를 bag/ulog로 집계한다.
- **에너지 효율**: `/vehicle/odom` 속도와 임무 완료 시간을 기반으로 이동 거리 대비 에너지 proxy를 계산한다.
- **특징 요약**:
  - APF-only: 계산량이 가장 낮고 반응형 회피에 유리
  - MPC-only: 정밀 회피와 제약 처리에 유리하나 CPU 부담 증가
  - Hybrid: 평시 APF + 위험구간 MPC로 연구 목표에 가장 직접적
