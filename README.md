# target_ws

ROS 2 Jazzy 기반 ERP42 Gazebo Sim 작업공간입니다.

## 실행 준비

1. ROS 2 환경을 먼저 불러옵니다.

```bash
source /opt/ros/jazzy/setup.bash
```

2. 워크스페이스를 빌드합니다.

```bash
cd /home/junguk/target_ws
colcon build
```

3. 빌드한 환경을 다시 불러옵니다.

```bash
source install/setup.bash
```

## 바로 실행하기

메인 실행 파일은 `my_robot_description` 패키지의 `master.launch.py`입니다.

```bash
ros2 launch my_robot_description master.launch.py
```

이 launch는 아래를 한 번에 실행합니다.

1. Gazebo Sim 서버 실행
2. `track.world` 월드 로드
3. ERP42 모델 스폰
4. `/cmd_vel` 과 `/odom` 브리지 연결
5. `path_publisher` 실행
6. `my_controller`의 `controller_node` 실행

## 주의할 점

1. 이 작업공간은 `gazebo_ros`가 아니라 `ros_gz_sim`과 `ros_gz_bridge`를 사용합니다. 즉, Gazebo Classic 실행법이 아니라 Gazebo Sim 실행법으로 봐야 합니다.
2. 컨트롤러 코드는 수정하지 않았고, 토픽 연결만 ROS 2 / Gazebo Sim 구조에 맞게 정리했습니다.
3. 실행 전에는 반드시 `source install/setup.bash`를 다시 해야 패키지와 launch 파일을 찾을 수 있습니다.
4. `master.launch.py`는 패키지 경로 기준으로 파일을 찾기 때문에, 파일을 다른 위치로 옮기면 launch도 함께 수정해야 합니다.
5. 시뮬레이터가 열리지만 로봇이 안 보이면 `ros_gz_sim`, `ros_gz_bridge`, `gz-sim` 설치 상태를 먼저 확인하세요.

## 사용한 오픈소스

이 작업공간에서 사용한 주요 오픈소스 프로젝트는 다음과 같습니다.

1. ROS 2
2. Gazebo Sim
3. ros_gz_sim
4. ros_gz_bridge
5. rclpy
6. rclcpp
7. geometry_msgs
8. nav_msgs

## 작업공간 구조

- `my_robot_description`: 로봇 모델, 월드, launch, 경로 퍼블리셔
- `my_controller`: 주행 제어 노드

## 기본 실행 순서 요약

```bash
source /opt/ros/jazzy/setup.bash
cd /home/junguk/target_ws
colcon build
source install/setup.bash
ros2 launch my_robot_description master.launch.py
```