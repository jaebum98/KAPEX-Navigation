# KAPEX Nav2

`navigation2_kapex`는 ROS 2 Humble용 Navigation2(Nav2)를 기반으로 개발한 KAPEX 내비게이션 워크스페이스입니다. KAPEX의 2D 지도, 경로 계획, 주행 제어를 담당합니다. [Navigation2 원본 README](navigation2/README.md)

기본 실행 파일은 [`bringup_launch.py`](navigation2/nav2_bringup/launch/bringup_launch.py)입니다.

## 1. 설치 및 빌드

**권장 설치 위치**는 KAPEX의 ROS 2 주행 PC입니다. 외부 PC에서 실행할 경우 로봇의 센서·오도메트리·TF를 수신하고 속도 명령을 로봇으로 보낼 수 있어야 합니다.

Ubuntu 22.04와 ROS 2 Humble을 사용합니다. ROS 2가 처음이라면 공식 설치 가이드에서 ROS 패키지 저장소를 설정하고 `ros-humble-desktop`을 설치합니다. 기본 launch는 RViz를 함께 실행하므로 화면을 띄울 수 있는 환경에서 실행합니다. [ROS 2 Humble Ubuntu 설치 가이드](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

```bash
sudo apt update
sudo apt install -y build-essential python3-colcon-common-extensions python3-rosdep \
  ros-humble-rviz2 ros-humble-robot-state-publisher libeigen3-dev libdlib-dev
```

처음 한 번만 `sudo rosdep init`을 실행합니다. 이미 초기화된 환경에서는 `rosdep update`부터 진행합니다. [rosdep 사용법](https://docs.ros.org/en/humble/Tutorials/Intermediate/Rosdep.html)

Nav2, Controller와 URDF 패키지를 함께 빌드합니다. 아래 명령은 `KAPEX_Library`에서 시작합니다. `cd navigation2_kapex`로 이동한 뒤에는 워크스페이스 루트에서 빌드와 이후 실행 예제를 진행합니다.

```bash
cd navigation2_kapex
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble \
  --skip-keys 'libeigen3-dev dlib' -y
colcon build --symlink-install
source install/setup.bash
ros2 pkg prefix --share nav2_bringup
ros2 pkg prefix --share my_robot_description
ros2 pkg prefix --share kapex_controller_selector
```

`--skip-keys`는 `dynamic_obstacle_tracker`에 선언된 `libeigen3-dev`와 `dlib`를 위의 APT 명령에서 설치했기 때문에 사용합니다. `nav2_bringup`의 경로는 이 워크스페이스의 `install/` 아래에 있어야 합니다. 빌드는 다른 Nav2 오버레이를 불러오지 않은 터미널에서 시작합니다.

컨트롤러 선택기 패키지의 이름이 바뀐 버전으로 업데이트할 때는 새 빌드·설치 디렉터리에서 다시 빌드하거나 기존 생성 디렉터리를 정리한 뒤 다시 빌드합니다. 별도 Nav2 파라미터 파일을 사용 중이면 선택기 설정의 최상위 키를 `kapex_controller_selector`로 맞춥니다.

## 2. 기본 지도에서 실행

새 터미널을 열었으면 `navigation2_kapex` 폴더에서 ROS 2와 빌드 결과를 다시 불러옵니다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
NAV2_SHARE="$(ros2 pkg prefix --share nav2_bringup)"
MAP_YAML="$NAV2_SHARE/maps/isaac_L8_kapex.yaml"

ros2 launch nav2_bringup bringup_launch.py map:="$MAP_YAML"
```

기본 launch는 정적 지도를 발행하는 `map_server`, Nav2, URDF를 읽는 `robot_state_publisher`, RViz를 실행합니다. 주행 전에 시뮬레이터 또는 로봇에서 센서와 오도메트리 발행을 시작하고, 외부 위치추정에서 `map → odom`과 `odom → lidar_2d_link`를 이어 주는 TF가 들어오는지 확인합니다. 현재 [localization launch](navigation2/nav2_bringup/launch/localization_launch.py#L239)의 lifecycle 관리 대상은 `map_server` 한 개입니다. RViz의 **2D Pose Estimate** 또는 RMS의 초기 위치 설정을 사용하려면 외부 위치추정 노드가 `/initialpose`를 받아야 합니다.

RViz의 RobotModel은 `lidar_2d_link`를 기준으로 KAPEX 1.5를 표시합니다. 메시와 표시 위치는 `my_robot_description` 패키지에 있으며, 메시 원본은 RMS와 같은 KAPEX GLB입니다. [로봇 URDF](my_robot_description/urdf/robot.urdf)

### 실행 인자

| 인자 | 기본값 | 용도 |
| --- | --- | --- |
| `map` | 필수 | 정적 지도 YAML의 절대 경로입니다. |
| `params_file` | 설치된 `params/nav2_params.yaml` | 사용자 설정 파일의 절대 경로로 바꿀 수 있습니다. |
| `use_sim_time` | `false` | 시뮬레이터가 `/clock`을 발행할 때 `true`로 설정합니다. 센서와 TF 타임스탬프도 같은 시간 기준을 사용해야 합니다. |
| `corridor_mask` | 비어 있음 | 선택 사항입니다. 지도와 정렬된 마스크 YAML을 지정하면 글로벌 costmap에 Keepout Filter를 추가합니다. |
| `autostart` / `use_composition` | 둘 다 `true` | lifecycle 자동 활성화 여부와 컴포넌트 컨테이너 사용 여부입니다. |
| `slam` | `false` | 기본값은 정적 지도 실행입니다. 이 문서의 명령은 정적 지도 구성을 사용합니다. |

```bash
# 사용 가능한 인자 조회
ros2 launch nav2_bringup bringup_launch.py --show-args

# /clock이 발행되는 시뮬레이터에서 실행
ros2 launch nav2_bringup bringup_launch.py map:="$MAP_YAML" use_sim_time:=true

# 기본 지도에 동봉된 통로 마스크를 적용하는 경우
ros2 launch nav2_bringup bringup_launch.py map:="$MAP_YAML" \
  corridor_mask:="$NAV2_SHARE/maps/isaac_L8_kapex_corridor_mask.yaml"
```

위 launch 명령은 용도에 맞게 하나를 실행합니다. 마스크를 다른 지도와 함께 쓰려면 이미지 크기, 해상도, 원점과 좌표계가 같은 위치를 가리키는지 확인합니다.

### 주행 전에 확인할 토픽과 TF

이름은 네임스페이스를 지정하지 않은 기본 실행 기준입니다. 여러 컴퓨터를 쓰는 경우 ROS 2 노드의 `ROS_DOMAIN_ID`를 맞춥니다.

| 토픽 또는 액션 | 타입 | 역할 |
| --- | --- | --- |
| `/isaac/lidar/scan` | `sensor_msgs/msg/LaserScan` | 외부 LiDAR가 로컬·글로벌 costmap에 장애물 관측을 제공합니다. |
| `/liorf_localization/mapping/odometry` | `nav_msgs/msg/Odometry` | 외부 위치추정이 BT Navigator에 전달하는 오도메트리입니다. |
| `/odometry/imu` | `nav_msgs/msg/Odometry` | `controller_server`와 `velocity_smoother`에 설정된 오도메트리 토픽입니다. |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `map_server`가 발행하는 정적 지도입니다. |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | BT Navigator가 목표 좌표를 받아 `/navigate_to_pose` 액션으로 넘깁니다. |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | 단일 목표로 이동하는 Nav2 액션입니다. |
| `/plan` | `nav_msgs/msg/Path` | `planner_server`가 발행하는 경로입니다. |
| `/orin/navigation/cmd_vel` | `geometry_msgs/msg/Twist` | `velocity_smoother`가 로봇 제어 계통으로 보내는 최종 속도 명령입니다. |

다른 터미널에서 같은 ROS 환경을 불러온 후 확인합니다. 주요 lifecycle 노드의 상태는 `active`여야 합니다.

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 topic info -v /isaac/lidar/scan
ros2 topic info -v /liorf_localization/mapping/odometry
ros2 topic info -v /odometry/imu
ros2 action info /navigate_to_pose
ros2 topic info -v /orin/navigation/cmd_vel
ros2 run tf2_ros tf2_echo map lidar_2d_link
```

RViz에서 Fixed Frame을 `map`으로 두고 지도 위 로봇 위치와 스캔이 맞는지 확인합니다. 시뮬레이터에서는 **Nav2 Goal**로 목표를 지정하고 `/plan`과 이동 결과를 확인할 수 있습니다.

## 3. 설정 파일

### Nav2 파라미터

기본 파일은 [`nav2_params.yaml`](navigation2/nav2_bringup/params/nav2_params.yaml)입니다. 센서 토픽이나 주행 파라미터를 변경할 때는 복사본을 만든 뒤 `params_file`로 지정할 수 있습니다.

```bash
cp -n "$NAV2_SHARE/params/nav2_params.yaml" ./nav2_params_local.yaml
ros2 launch nav2_bringup bringup_launch.py map:="$MAP_YAML" \
  params_file:="$PWD/nav2_params_local.yaml"
```

| 설정 블록 | 현재 설정과 변경 시 확인할 항목 |
| --- | --- |
| `bt_navigator` | 목표 처리와 재계획을 수행합니다. 현재 Navigator의 `global_frame`은 `odom`, `robot_base_frame`은 `lidar_2d_link`입니다. `default_nav_to_pose_bt_xml`은 [컨트롤러 선택 BT](navigation2/nav2_bt_navigator/behavior_trees/navigate_to_pose_with_controller_selector.xml)를 가리킵니다. |
| `planner_server` | BT의 기본 planner는 `GridBased`입니다. Smac State Lattice를 사용하며 5 cm 격자와 0.5 m 회전 반경, 차동 구동 모션 프리미티브가 지정돼 있습니다. `NavFn`도 등록돼 있고 `use_astar: false`이므로 Dijkstra 방식으로 동작합니다. |
| `controller_server` | `RPP`(Regulated Pure Pursuit)와 `MPPI`를 모두 등록합니다. RPP의 `desired_linear_vel`과 `lookahead_dist`는 희망 속도와 경로 추종 시 앞을 보는 거리를 설정합니다. MPPI는 Rotation Shim과 `DiffDrive` 모델을 사용하며 `time_steps`와 `model_dt`가 예측 구간을 결정합니다. |
| `kapex_controller_selector` | FollowPath 피드백의 남은 거리에 따라 컨트롤러 ID를 `/controller_selector`에 발행합니다. 전환 기준은 근거리 0.5 m, 원거리 0.7 m이며 현재 선택되는 ID는 두 경우 모두 `RPP`입니다. BT XML의 기본 컨트롤러는 `MPPI`이며 선택 메시지가 없을 때 사용됩니다. |
| `local_costmap` | `map` 프레임에서 로봇 주변 10 m × 10 m를 0.06 m 해상도로 갱신합니다. 활성 레이어는 LiDAR 장애물과 inflation입니다. `footprint`는 충돌 검사에 쓰는 로봇 외곽을, `inflation_radius`는 장애물 주변에 비용을 부여하는 반경을 정의합니다. |
| `global_costmap` | `map` 프레임에서 정적 지도, LiDAR 장애물과 inflation을 합칩니다. 현재 해상도는 0.05 m입니다. 지도나 이 값을 변경할 때는 State Lattice의 프리미티브 해상도도 맞춥니다. |
| `map_server` | 지도와 발행 프레임을 다룹니다. 기본 bringup에서 `yaml_filename`은 launch의 `map:=...` 값으로 지정됩니다. |
| `smoother_server` / `behavior_server` | 경로 스무딩 플러그인과 회전·후진·대기 등 복구에 쓰는 동작의 설정입니다. |
| `velocity_smoother` | `cmd_vel_nav` 입력에 속도·가속도 제한을 적용합니다. 기본 `OPEN_LOOP`, 20 Hz이며 최종 출력은 launch에서 `/orin/navigation/cmd_vel`로 리맵됩니다. [속도 리맵](navigation2/nav2_bringup/launch/navigation_launch.py#L176) |

### 지도 YAML과 PGM

기본 지도는 [`isaac_L8_kapex.yaml`](navigation2/nav2_bringup/maps/isaac_L8_kapex.yaml)과 같은 폴더에 있는 PGM 한 쌍입니다. 다른 컴퓨터로 옮길 때 두 파일을 함께 복사합니다.

| 지도 키 | 의미 |
| --- | --- |
| `image` | PGM 파일 경로입니다. 상대 경로는 지도 YAML이 있는 폴더를 기준으로 합니다. |
| `resolution` | 한 셀의 크기입니다. 기본 지도는 `0.05` m/셀입니다. |
| `origin` | 이미지 왼쪽 아래 모서리의 `[x, y, yaw]`입니다. 단위는 m, m, rad이며 기본 지도는 `[-51.2, -51.2, 0.0]`입니다. |
| `mode`, `negate`, `occupied_thresh`, `free_thresh` | 기본 `trinary` 모드는 픽셀을 점유·자유·미관측 셀로 분류합니다. 이 지도의 설정(`negate: 0`, `0.65`, `0.196`)에서는 검정(0)이 점유, 흰색(255)이 자유, 회색(205)이 미관측입니다. [지도 로더 소스](navigation2/nav2_map_server/src/map_io.cpp#L201) |

## 4. PCD를 PGM 지도와 YAML로 변환

변환 스크립트는 PCD의 XYZ 좌표를 XY 격자로 투영해 Nav2가 읽을 PGM과 지도 YAML을 만듭니다. 입력 PCD는 미터 단위이며 Z축이 위쪽이어야 합니다. 실제 주행에 사용할 점군의 XY 위치와 방향은 위치추정의 `map` 프레임에 맞춰 준비합니다. [변환 스크립트](pcd_to_pgm/pcd_to_pgm.py)

### 변환 도구 설치

x86_64 Ubuntu 22.04에서 다음 패키지를 설치합니다. PCD 입력은 Open3D가 읽습니다. [Open3D 점군 읽기 API](https://www.open3d.org/docs/release/python_api/open3d.io.read_point_cloud.html)

```bash
sudo apt install -y python3-open3d python3-numpy python3-yaml
```

### 샘플 PCD 실행

`navigation2_kapex` 워크스페이스 루트에서 아래 명령을 실행합니다. 첫 번째 인자는 입력 PCD이고, 두 번째 인자는 확장자를 뺀 출력 경로입니다. 예제는 상위 `KAPEX_Library` 폴더의 `Humanoid_RMS`에 있는 샘플을 읽어 워크스페이스 아래 `generated/l8_pcd.pgm`과 `generated/l8_pcd.yaml`을 만듭니다.

```bash
python3 src/pcd_to_pgm/pcd_to_pgm.py \
  ../Humanoid_RMS/models/GlobalMap_sample_120k.pcd generated/l8_pcd
```

스크립트는 생성한 두 파일의 경로, 격자 안에 들어온 점 수와 자유·점유·미관측 셀 수를 출력합니다. 같은 입력으로 다시 변환할 때는 새 출력 이름을 지정하면 결과를 비교할 수 있습니다.

### 현장 점군의 높이 파라미터 설정

점군에서 평평한 바닥의 Z 좌표와 주행에 영향을 주는 장애물 높이를 확인합니다. 모든 높이 인자의 단위는 m입니다. `--floor-z`는 점군 좌표계의 절대 Z이고, 장애물 높이 두 개는 그 바닥에서 잰 높이입니다.

| 인자 | 기본값 | 설정 방법 |
| --- | --- | --- |
| `--floor-z` | `0.0` | 바닥의 Z 좌표입니다. 점군에서 실제 바닥이 `-0.12` m에 있으면 `--floor-z -0.12`를 사용합니다. |
| `--floor-tolerance` | `0.05` | 바닥으로 간주할 Z 오차입니다. 기본값이면 `floor_z ± 0.05` m의 점이 바닥 후보입니다. 바닥 관측이 끊겨 보이면 기준 높이와 이 범위를 함께 확인합니다. |
| `--obstacle-min-height` | `0.20` | 바닥 위에서 장애물로 볼 최소 높이입니다. 더 낮은 구조물도 지도에 표시해야 하면 실제 구조물 높이를 기준으로 조정합니다. |
| `--obstacle-max-height` | `0.60` | 바닥 위에서 장애물로 볼 최대 높이입니다. 주행 경로를 가로막는 구조물의 관측 높이가 범위에 들어오는지 확인합니다. |

예를 들어 바닥이 Z `-0.12` m이면 아래 설정에서 바닥 범위는 Z `-0.17`~`-0.07` m, 장애물 범위는 Z `0.08`~`0.48` m입니다. `PCD_FILE`과 높이 값은 현장 PCD에 맞게 바꿉니다.

```bash
PCD_FILE="/absolute/path/to/site.pcd"
python3 src/pcd_to_pgm/pcd_to_pgm.py "$PCD_FILE" generated/site_map \
  --floor-z -0.12 \
  --floor-tolerance 0.05 \
  --obstacle-min-height 0.20 \
  --obstacle-max-height 0.60
```

### 지도 격자와 변환 결과 확인

지도 격자는 [스크립트 상단의 상수](pcd_to_pgm/pcd_to_pgm.py#L12)에 정의돼 있습니다. 아래 기본값은 L8 지도와 같은 격자를 만듭니다.

| 스크립트 상수 | 값 | 의미 |
| --- | --- | --- |
| `WIDTH`, `HEIGHT` | `2048`, `2048` | X, Y 방향의 셀 개수입니다. |
| `RESOLUTION` | `0.05` | 한 셀의 크기입니다. 단위는 m입니다. |
| `ORIGIN_X`, `ORIGIN_Y` | `-51.2`, `-51.2` | 지도 왼쪽 아래 모서리의 XY 좌표입니다. |

기본 격자에 포함되는 범위는 X, Y 모두 `-51.2 ≤ 좌표 < 51.2` m입니다. 출력에서 격자에 들어온 점의 비율이 낮으면 점군의 XY 정렬과 격자 범위를 확인합니다. 범위를 넓힐 때는 원하는 좌표를 덮도록 원점과 셀 개수를 조정해 다시 변환합니다.

바닥 점이 있는 셀은 자유, 장애물 범위의 점이 있는 셀은 점유입니다. 같은 셀에서는 점유가 우선하며 두 범위에서 모두 관측되지 않은 셀은 미관측으로 남습니다. 점군이 성기거나 바닥 관측이 적으면 통로도 회색으로 남을 수 있습니다. 미리보기에서 벽과 통로 위치가 현장과 일치하는지 확인합니다.

### 생성된 지도 YAML 확인

샘플 변환에서 생성한 `generated/l8_pcd.yaml`에는 다음 값이 들어갑니다. `image`는 이 YAML이 있는 폴더를 기준으로 PGM을 찾습니다. 결과를 배포할 때는 PGM과 YAML을 함께 복사합니다.

```yaml
image: l8_pcd.pgm
mode: trinary
resolution: 0.05
origin: [-51.2, -51.2, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

### RViz에서 미리보기

`navigation2_kapex`에서 빌드한 ROS 2 환경을 불러온 뒤 지도 서버만 실행해 YAML을 확인합니다. 출력 경로를 바꿨다면 `NEW_MAP`에 변환 결과의 YAML 경로를 지정합니다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
NEW_MAP="$PWD/generated/l8_pcd.yaml"
ros2 run nav2_map_server map_server --ros-args -r __node:=pcd_map_preview \
  -p yaml_filename:="$NEW_MAP" -p topic_name:=/pcd_map_preview/map
```

다른 터미널에서 같은 ROS 환경을 불러온 뒤 지도 서버를 활성화합니다. `width`, `height`, `resolution`, `origin`을 확인하고 RViz에서 Map 표시의 토픽을 `/pcd_map_preview/map`, Durability Policy를 `Transient Local`로 설정하면 지도를 볼 수 있습니다.

```bash
ros2 lifecycle set /pcd_map_preview configure
ros2 lifecycle set /pcd_map_preview activate
ros2 topic echo /pcd_map_preview/map --once --qos-durability transient_local --field info
```

### Nav2 설정에 연결하고 실행

미리보기 서버를 종료한 뒤 `navigation2_kapex`에서 Nav2를 실행합니다. 지도만 교체할 때는 변환한 YAML의 절대 경로를 `map:=`에 전달하면 기본 주행 파라미터로 실행됩니다. 사이트별 파라미터까지 설정하려면 아래 복사본을 사용하는 방식으로 실행합니다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
NEW_MAP="$PWD/generated/l8_pcd.yaml"
ros2 launch nav2_bringup bringup_launch.py map:="$NEW_MAP"
```

사이트별 설정을 함께 저장하려면 ROS 환경을 불러온 터미널에서 기본 파라미터 파일을 복사합니다. 기존 복사본이 있으면 `cp -n`은 그 파일을 유지합니다.

```bash
NAV2_SHARE="$(ros2 pkg prefix --share nav2_bringup)"
PARAMS_FILE="$PWD/nav2_params_local.yaml"
cp -n "$NAV2_SHARE/params/nav2_params.yaml" "$PARAMS_FILE"
realpath "$PWD/generated/l8_pcd.yaml"
```

`nav2_params_local.yaml`의 기존 `map_server` 블록에서 `yaml_filename`에 위 명령이 출력한 실제 절대 경로를 적습니다. 이 키는 `map_server`를 파라미터 파일로 직접 실행할 때 읽습니다. KAPEX의 `bringup_launch.py`에서는 실행 시 전달한 `map:=` 값으로 이 키를 덮어쓰므로, 전체 Nav2를 실행할 때는 지도 경로와 파라미터 파일을 함께 전달합니다. [지도 경로를 적용하는 launch 코드](navigation2/nav2_bringup/launch/localization_launch.py#L246)

```yaml
map_server:
  ros__parameters:
    use_sim_time: false
    yaml_filename: "/absolute/path/to/navigation2_kapex/generated/l8_pcd.yaml"
```

아래 명령은 저장한 `yaml_filename`을 읽어 `map:=`에 전달합니다.

```bash
PARAMS_FILE="$PWD/nav2_params_local.yaml"
NEW_MAP="$(python3 - "$PARAMS_FILE" <<'PY'
import sys
import yaml

with open(sys.argv[1], encoding="utf-8") as stream:
    params = yaml.safe_load(stream)
print(params["map_server"]["ros__parameters"]["yaml_filename"])
PY
)"

test -f "$NEW_MAP" && ros2 launch nav2_bringup bringup_launch.py \
  map:="$NEW_MAP" params_file:="$PARAMS_FILE"
```

기본 변환 결과는 0.05 m/셀이라 현재 `global_costmap`과 `GridBased` State Lattice 설정에 맞습니다. 해상도를 바꿔 변환하는 경우에는 글로벌 costmap의 `resolution`과 `planner_server.ros__parameters.GridBased.lattice_filepath`의 프리미티브 해상도를 새 지도에 맞춥니다. 생성 지도에 미관측 영역이 많으면 경로를 확인합니다. 현재 두 planner의 `allow_unknown: true` 설정은 미관측 셀을 통한 경로를 허용합니다.

실행 후 다른 터미널에서 같은 ROS 환경을 불러와 적용된 경로와 지도 정보를 조회합니다.

```bash
ros2 param get /map_server yaml_filename
ros2 topic echo /map --once --qos-durability transient_local --field info
```
