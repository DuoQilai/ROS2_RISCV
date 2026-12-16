#!/usr/bin/env bash
# COM260 Kit course; Gazebo and RViz run on the x86 host.
set -Eeuo pipefail
trap 'printf "Error: setup failed at line %s (exit %s).\n" "$LINENO" "$?" >&2' ERR
die() { printf 'Error: %s\n' "$*" >&2; exit 1; }

root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
workspace="$HOME/ros2_course_com260_ws"
workspace_marker=.com260-ch01-workspace
env_dir="$HOME/.config/ros2-course-com260"
packages=(lifecycle_demo_cpp robot_sim_demo)
dependencies=(
  build-essential cmake gdb clangd python3-colcon-common-extensions
  python3-pytest rsync
  ros-humble-ros-base ros-humble-demo-nodes-cpp ros-humble-example-interfaces
  ros-humble-rmw-cyclonedds-cpp ros-humble-teleop-twist-keyboard
  ros-humble-ament-cmake-python ros-humble-ament-cmake-pytest
  ros-humble-rclcpp-lifecycle ros-humble-geometry-msgs
  ros-humble-rclcpp-action ros-humble-action-msgs ros-humble-rcl-interfaces
  ros-humble-tf2 ros-humble-tf2-ros ros-humble-tf2-geometry-msgs ros-humble-tf2-tools
  ros-humble-launch-ros
  ros-humble-sensor-msgs ros-humble-rosgraph-msgs ros-humble-nav-msgs
  ros-humble-rosidl-default-generators ros-humble-rosidl-default-runtime
)
mode=${1:---help}
case "$mode" in
  --prepare-ch21-slam|--build-ch21-slam|--build-ch21-lvi|--build-ch21-frameworks|--prepare-ch26-moveit|--build-ch26|--build-ch27|--build-ch28|--build-ch29|--prepare-ch31|--build-ch30|--build-ch31|--build-ch32) ;;
  --dry-run|--install-deps|--install-deps-ch20-ch21|--install-deps-ch24-ch25|--build|--build-ch02|--build-ch03|--build-ch04|--build-ch05|--build-ch06|--build-ch07|--build-ch08|--build-ch09|--build-ch10|--build-ch16|--build-ch17|--build-ch18|--build-ch19|--build-ch20|--build-ch21|--build-ch22|--build-ch23|--build-ch24|--build-ch25) ;;
  --help)
    printf '%s\n' 'Usage: bash setup_course_k3_com260_kit.sh --dry-run|--install-deps|--install-deps-ch20-ch21|--install-deps-ch24-ch25|--build|--build-ch02|--build-ch03|--build-ch04|--build-ch05|--build-ch06|--build-ch07|--build-ch08|--build-ch09|--build-ch10|--build-ch16|--build-ch17|--build-ch18|--build-ch19|--build-ch20|--build-ch21|--build-ch22|--build-ch23|--build-ch24|--build-ch25|--prepare-ch21-slam|--build-ch21-slam|--build-ch21-lvi|--build-ch21-frameworks|--prepare-ch26-moveit|--build-ch26|--build-ch27|--build-ch28|--build-ch29|--prepare-ch31|--build-ch30|--build-ch31|--build-ch32' \
      '--dry-run       Resolve chapter 1-8 dependencies without installing them.' \
      '--install-deps  Install chapter 1-8 dependencies; sudo may ask for your password.' \
      '--install-deps-ch20-ch21  Install BehaviorTree.CPP, OpenCV and Open3D dependencies.' \
      '--install-deps-ch24-ch25  Install Eigen and Open3D for arm examples.' \
      '--build         Build/test the two chapter 1 packages in ~/ros2_course_com260_ws.' \
      '--build-ch02    Build the two chapter 2 packages in the same course workspace.' \
      '--build-ch03    Build/test the four chapter 3 packages in the same course workspace.' \
      '--build-ch04    Build the seven chapter 4 packages in the same course workspace.' \
      '--build-ch05    Build the ten chapter 5 action packages in the same course workspace.' \
      '--build-ch06    Build the chapter 6 C++ parameter and Launch package.' \
      '--build-ch07    Build the two chapter 7 C++ TF packages.' \
      '--build-ch08    Install the chapter 8 model packages; GUI runs on x86.' \
      '--build-ch09    Build chapter 9 sensor_reader in the isolated ch09-ch10 workspace.' \
      '--build-ch10    Build chapter 10 C++ SLAM helpers in the isolated ch09-ch10 workspace.' \
      '--build-ch16    Build the chapter 16 lifecycle, navigation and planning examples.' \
      '--build-ch17    Build the chapter 17 costmap, map loading and obstacle examples.' \
      '--build-ch18    Build/test the chapter 18 global planning and path optimization examples.' \
      '--build-ch19    Build/test the chapter 19 DWA and pure pursuit examples.' \
      '--build-ch20    Build the behavior-tree and recovery examples.' \
      '--build-ch21    Build/test the camera and visual SLAM teaching examples.' \
      '--build-ch22    Build the RGB-D acquisition and sensor fusion examples.' \
      '--build-ch23    Build the one-command mapping and navigation examples.' \
      '--build-ch24    Build the arm kinematics and joint-state examples.' \
      '--build-ch25    Build the arm models, state publisher and mesh tools.' \
      '--prepare-ch26-moveit  Extract native MoveIt dependencies in a private directory.' \
      '--build-ch26    Build the MoveIt configuration, services and planning examples.' \
      '--build-ch27    Build the MoveIt C++ motion and kinematics examples.' \
      '--build-ch28    Build the Cartesian path and obstacle planning examples.' \
      '--build-ch29    Build the grasp pose and pick-and-place examples.' \
      '--build-ch30    Build the image and camera calibration examples.' \
      '--prepare-ch31  Extract native vision messages and ONNX Runtime headers locally.' \
      '--build-ch31    Build the color and YOLOv8 examples.' \
      '--build-ch32    Build the tag and hand-eye examples.' \
      '--prepare-ch21-slam  Build pinned ORB-SLAM3 dependencies in the user directory.' \
      '--build-ch21-slam    Build the C++ RGB-D node and bag trajectory evaluator.' \
      '--build-ch21-lvi     Build LVI-SAM and its private libraries for the handheld dataset.' \
      '--build-ch21-frameworks  Build isolated native DSO and VINS-Mono frameworks.'
    exit 0 ;;
  *) printf 'Unknown option: %s\n' "$mode" >&2; exit 2 ;;
esac
[[ $# -eq 1 ]] || die 'Expected exactly one option; see --help.'
[[ $(uname -s) == Linux && $(uname -m) == riscv64 ]] || die 'Run this installer on the COM260 riscv64 Linux board.'
[[ $EUID -ne 0 ]] || die 'Run as the normal course user; --install-deps requests sudo when needed.'
[[ -r /etc/os-release ]] || die 'Cannot read /etc/os-release.'
source /etc/os-release
[[ ${ID:-} == bianbu ]] || die 'Bianbu is required.'
dpkg --compare-versions "${VERSION_ID:-0}" ge 4.0.1 || die 'Bianbu 4.0.1 or later is required.'
[[ -r /proc/device-tree/model ]] || die 'Cannot read the board model from /proc/device-tree/model.'
model=$(tr -d '\0' </proc/device-tree/model)
[[ $model == *K3*Com260* ]] || die 'This installer requires a SpacemiT K3 COM260 board.'
printf 'MODEL=%s OS=%s ROS=humble WORKSPACE=%s\n' "$model" "$VERSION_ID" "$workspace"

vision_deps="$HOME/ros2_course_com260_ch30_ch32_deps"
if [[ $mode == --prepare-ch31 ]]; then
  mkdir -p "$vision_deps/root"
  cd "$vision_deps"
  apt-get download ros-humble-vision-msgs libonnxruntime-dev libonnxruntime1.23
  for pkg in ros-humble-vision-msgs libonnxruntime-dev libonnxruntime1.23; do
    dpkg-deb -x "$pkg"_*.deb root
  done
  exit 0
fi
if [[ $mode == --prepare-ch26-moveit ]]; then
  exec bash "$root/course_support/k3_com260_kit/scripts/prepare-moveit-deps.bash"
fi

if [[ $mode == --build-ch21-lvi ]]; then
  exec bash "$root/course_support/k3_com260_kit/lvi_sam/build.bash"
fi

if [[ $mode == --prepare-ch21-slam ]]; then
  exec bash "$root/course_support/k3_com260_kit/scripts/prepare-visual-slam.bash"
fi

if [[ $mode == --build-ch21-frameworks ]]; then
  exec bash "$root/course_support/k3_com260_kit/visual_slam/build-frameworks.bash"
fi
if [[ $mode == --install-deps-ch24-ch25 ]]; then
  dependencies=(libeigen3-dev libopen3d-dev)
  apt-get --simulate --no-remove --no-upgrade --no-install-recommends install "${dependencies[@]}"
  sudo apt-get install -y --no-remove --no-upgrade --no-install-recommends "${dependencies[@]}"
  exit 0
fi
if [[ $mode == --install-deps-ch20-ch21 ]]; then
  dependencies=(libopencv-dev libopen3d-dev ros-humble-cv-bridge
    ros-humble-image-transport-plugins ros-humble-behaviortree-cpp-v3)
  apt-get --simulate --no-remove --no-upgrade --no-install-recommends install "${dependencies[@]}"
  sudo apt-get install -y --no-remove --no-upgrade --no-install-recommends "${dependencies[@]}"
  exit 0
fi
if [[ $mode == --dry-run ]]; then
  apt-get --simulate --no-remove --no-install-recommends install "${dependencies[@]}"
  exit 0
fi
if [[ $mode == --install-deps ]]; then
  sudo apt-get update
  sudo apt-get install -y --no-remove --no-install-recommends "${dependencies[@]}"
  exit 0
fi

[[ -z ${ROS_DISTRO:-} || $ROS_DISTRO == humble ]] || die 'Open a clean terminal without another ROS distribution loaded.'
[[ -r /opt/ros/humble/setup.bash ]] || die 'ROS 2 Humble is missing; run --install-deps first.'
for command in python3 cmake g++; do
  command -v "$command" >/dev/null || die "Missing $command; run --install-deps first."
done
python3 -c 'import colcon_core' || die 'The colcon Python module is missing; run --install-deps first.'
chapter=01
source_root="$root/src_k3_pico_itx"
if [[ $mode == --build-ch02 ]]; then
  chapter=02
  packages=(hello_pkg_cpp name_demo_cpp)
  source_root="$root/src_k3_com260_kit"
fi
if [[ $mode == --build-ch03 ]]; then
  chapter=03
  packages=(topic_demo_interfaces topic_demo_cpp sensor_interfaces sensor_pub_cpp)
  source_root="$root/src_k3_com260_kit"
fi
if [[ $mode == --build-ch04 ]]; then
  chapter=04
  packages=(service_demo_interfaces service_demo_cpp service_demo_lab_cpp weather_interfaces weather_srv speed_interfaces speed_control)
  source_root="$root/src_k3_com260_kit"
fi
if [[ $mode == --build-ch05 ]]; then
  chapter=05
  packages=(action_demo_interfaces action_demo_cpp action_demo_lab_interfaces action_demo_lab_cpp dishes_action_interfaces dishes_action_lab tracking_interfaces tracking_server pose_nav_interfaces pose_nav_action)
  source_root="$root/src_k3_com260_kit"
fi
if [[ $mode == --build-ch06 ]]; then
  chapter=06
  packages=(param_demo_cpp)
  source_root="$root/src_k3_com260_kit"
fi
if [[ $mode == --build-ch07 ]]; then
  chapter=07
  packages=(tf_demo_cpp tf_demo_lab_cpp)
  source_root="$root/src_k3_com260_kit"
fi
if [[ $mode == --build-ch08 ]]; then
  chapter=08
  packages=(urdf_demo_ros2 urdf_demo)
  source_root="$root/src_k3_com260_kit"
fi
if [[ $mode == --build-ch09 || $mode == --build-ch10 ]]; then
  workspace="$HOME/ros2_course_com260_ch09_ch10_ws"
  env_dir="$HOME/.config/ros2-course-com260-ch09-ch10"
  source_root="$root/src_k3_com260_kit"
  chapter=09
  packages=(sim_demo)
  if [[ $mode == --build-ch10 ]]; then
    chapter=10
    packages=(slam_lab slam_sim_demo_ros2 slam_teaching_cpp param_demo_cpp)
    [[ -r "$HOME/ros2_course_com260_ch09_ch10_deps_ws/install/setup.bash" ]] || die 'Prepare the chapter 10 interface underlay with prepare-ch09-ch10-interfaces.bash first.'
  fi
fi
# Chapter 1 packages are shared unchanged with the Pico edition.
if [[ $mode == --build-ch16 || $mode == --build-ch17 ]]; then
  workspace="$HOME/ros2_course_com260_ch16_ch17_ws"
  workspace_marker=.com260-ch16-ch17
  env_dir="$HOME/.config/ros2-course-com260-ch16-ch17"
  source_root="$root/src_k3_com260_kit"
  chapter=16
  packages=(custom_nav_component navigation_client_cpp global_planner_client navigation_lab_cpp)
  if [[ $mode == --build-ch17 ]]; then
    chapter=17
    packages=(costmap_demo map_loader obstacle_layer_processor costmap_debugger navigation_lab_cpp)
  fi
  [[ -r "$HOME/ros2_course_com260_ch09_ch10_deps_ws/install/setup.bash" ]] || die 'Prepare the chapter 10 Nav2 interface underlay first.'
fi
if [[ $mode == --build-ch18 || $mode == --build-ch19 ]]; then
  workspace="$HOME/ros2_course_com260_ch18_ch19_ws"
  workspace_marker=.com260-ch18-ch19
  env_dir="$HOME/.config/ros2-course-com260-ch18-ch19"
  source_root="$root/src_k3_com260_kit"
  chapter=18
  packages=(costmap_demo grid_path_planner hybrid_astar_planner path_optimizer global_planner_client navigation_client_cpp navigation_lab_cpp)
  if [[ $mode == --build-ch19 ]]; then
    chapter=19
    packages=(costmap_demo grid_path_planner dwa_planner rpp_controller global_planner_client navigation_client_cpp navigation_lab_cpp)
  fi
  [[ -r "$HOME/ros2_course_com260_ch09_ch10_deps_ws/install/setup.bash" ]] || die 'Prepare the chapter 10 Nav2 interface underlay first.'
fi
if [[ $mode == --build-ch20 || $mode == --build-ch21 || $mode == --build-ch21-slam ]]; then
  workspace="$HOME/ros2_course_com260_ch20_ch21_ws"
  workspace_marker=.com260-ch20-ch21
  env_dir="$HOME/.config/ros2-course-com260-ch20-ch21"
  source_root="$root/src_k3_com260_kit"
  chapter=20
  packages=(recovery_demo_cpp behavior_tree_demo_cpp multi_robot_scheduler navigation_client_cpp navigation_lab_cpp)
  if [[ $mode == --build-ch21 ]]; then
    chapter=21
    packages=(camera_geometry camera_processor orb_feature_extractor direct_image_alignment rgbd_slam vins_mono)
  fi
  if [[ $mode == --build-ch21-slam ]]; then
    chapter=21
    packages=(orbslam3 visual_slam_eval)
    [[ -r "$HOME/ros2_course_com260_ch21_slam/env.bash" ]] || die 'Run --prepare-ch21-slam first.'
  fi
  [[ -r "$HOME/ros2_course_com260_ch09_ch10_deps_ws/install/setup.bash" ]] || die 'Prepare the chapter 10 Nav2 interface underlay first.'
fi
if [[ $mode == --build-ch22 || $mode == --build-ch23 ]]; then
  workspace="$HOME/ros2_course_com260_ch22_ch23_ws"
  workspace_marker=.com260-ch22-ch23
  env_dir="$HOME/.config/ros2-course-com260-ch22-ch23"
  source_root="$root/src_k3_com260_kit"
  chapter=22
  packages=(realsense_lab sensor_fusion_cpp)
  if [[ $mode == --build-ch23 ]]; then
    chapter=23
    packages=(slam_bringup_lab nav_bringup_lab auto_explorer map_tools_cpp navigation_console fleet_scheduler)
  fi
  [[ -r "$HOME/ros2_course_com260_ch09_ch10_deps_ws/install/setup.bash" ]] || die 'Prepare the chapter 10 Nav2 interface underlay first.'
fi
if [[ $mode == --build-ch24 || $mode == --build-ch25 ]]; then
  workspace="$HOME/ros2_course_com260_ch24_ch25_ws"
  workspace_marker=.com260-ch24-ch25
  env_dir="$HOME/.config/ros2-course-com260-ch24-ch25"
  source_root="$root/src_k3_com260_kit"
  chapter=24
  packages=(arm_kinematics_cpp arm_joint_pub_lab arm_description)
  if [[ $mode == --build-ch25 ]]; then
    chapter=25
    packages=(arm_description my_arm_description arm_state_publisher mesh_tools_cpp)
  fi
fi
if [[ $mode == --build-ch26 || $mode == --build-ch27 || $mode == --build-ch28 || $mode == --build-ch29 ]]; then
  workspace="$HOME/ros2_course_com260_ch26_ch27_ws"
  workspace_marker=.com260-ch26-ch27
  env_dir="$HOME/.config/ros2-course-com260-ch26-ch27"
  source_root="$root/src_k3_com260_kit"
  chapter=${mode#--build-ch}
  packages=(xarm_ros2_arm_only xarm_moveit_config moveit_fk_ik_lab_cpp moveit_motion_lab_cpp moveit_basics_cpp moveit_planning_cpp)
  [[ -r "$HOME/ros2_course_com260_ch26_ch27_deps/env.bash" ]] || die 'Run --prepare-ch26-moveit first.'
  if [[ $chapter == 28 || $chapter == 29 ]]; then
    workspace="$HOME/ros2_course_com260_ch28_ch29_ws"
    workspace_marker=.com260-ch28-ch29
    env_dir="$HOME/.config/ros2-course-com260-ch28-ch29"
    packages+=(moveit_cartesian_cpp moveit_cartesian_lab_cpp moveit_scene_cpp)
    if [[ $mode == --build-ch29 ]]; then packages+=(moveit_grasp_cpp moveit_pick_place_lab_cpp); fi
  fi
fi
if [[ $mode == --build-ch3[012] ]]; then
  workspace="$HOME/ros2_course_com260_ch30_ch32_ws"
  workspace_marker=.com260-ch30-ch32
  env_dir="$HOME/.config/ros2-course-com260-ch30-ch32"
  source_root="$root/src_k3_com260_kit"
  chapter=${mode#--build-ch}
  packages=(vision_camera_cpp)
  if [[ $chapter == 31 ]]; then
    [[ -d $vision_deps/root/opt/ros/humble/share/vision_msgs ]] || die 'Run --prepare-ch31 first.'
    packages+=(color_detection_cpp yolo_detection_cpp)
  fi
  if [[ $chapter == 32 ]]; then
    [[ -r "$HOME/.config/ros2-course-com260-ch28-ch29/env.bash" ]] || die 'Build chapter 28 first.'
    packages+=(tag_pose_cpp handeye_motion_cpp)
  fi
  export CMAKE_BUILD_PARALLEL_LEVEL=3
fi
sources=()
for package in "${packages[@]}"; do
  [[ -f "$source_root/$package/package.xml" ]] || die "Missing package source: $source_root/$package; sync the chapter files first."
  sources+=("$source_root/$package")
done
if [[ $chapter == 26 || $chapter == 27 || $chapter == 28 || $chapter == 29 ]]; then
  sources+=("$root/src/xarm_description")
  packages+=(xarm_description)
fi
[[ ! -e $workspace || -f $workspace/$workspace_marker ]] || die "Refusing to reuse an unmarked workspace: $workspace"
mkdir -p "$workspace"
touch "$workspace/$workspace_marker"
set +u
source /opt/ros/humble/setup.bash
if [[ $mode == --build-ch21-slam ]]; then
  source "$HOME/ros2_course_com260_ch21_slam/env.bash"
fi
if [[ $chapter == 10 || $chapter == 16 || $chapter == 17 || $chapter == 18 || $chapter == 19 || $chapter == 20 || $chapter == 21 || $chapter == 22 || $chapter == 23 ]]; then
  source "$HOME/ros2_course_com260_ch09_ch10_deps_ws/install/setup.bash"
fi
cmake_extra=()
if [[ $chapter == 31 ]]; then
  export CMAKE_PREFIX_PATH="$vision_deps/root/opt/ros/humble:$CMAKE_PREFIX_PATH"
  cmake_extra=(-DVISION_DEPS="$vision_deps/root")
fi
if [[ $chapter == 26 || $chapter == 27 || $chapter == 28 || $chapter == 29 || $chapter == 32 ]]; then
  source "$HOME/ros2_course_com260_ch26_ch27_deps/env.bash"
  if [[ $chapter == 32 ]]; then
    source "$HOME/ros2_course_com260_ch28_ch29_ws/install/local_setup.bash"
  fi
  cmake_extra=(-DCMAKE_FIND_ROOT_PATH="$COM260_MOVEIT_ROOT" -DCMAKE_FIND_ROOT_PATH_MODE_PROGRAM=NEVER
    -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH -DCMAKE_FIND_ROOT_PATH_MODE_LIBRARY=BOTH -DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=BOTH
    -Dfcl_DIR="$HOME/ros2_course_com260_ch26_ch27_deps/fcl/lib/cmake/fcl"
    -Doctomap_DIR="$COM260_MOVEIT_ROOT/opt/ros/humble/share/octomap")
  export CMAKE_BUILD_PARALLEL_LEVEL=2
fi
set -u
cd "$workspace"
python3 -m colcon list --base-paths "${sources[@]}"
python3 -m colcon build --base-paths "${sources[@]}" --packages-select "${packages[@]}" \
  --executor sequential --symlink-install --event-handlers console_direct+ \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug -DCMAKE_EXPORT_COMPILE_COMMANDS=ON "${cmake_extra[@]}"
if [[ $chapter == 01 || $chapter == 03 ]]; then
  python3 -m colcon test --base-paths "${sources[@]}" --packages-select "${packages[@]}" \
    --event-handlers console_direct+ --return-code-on-test-failure
  if [[ $chapter == 03 ]]; then
    python3 -m colcon test-result --test-result-base build/sensor_interfaces --verbose
  else
    python3 -m colcon test-result --verbose
  fi
fi
if [[ $chapter == 18 || $chapter == 19 || $chapter == 20 || $chapter == 21 || $chapter == 22 || $chapter == 23 || $chapter == 24 ]]; then
  python3 -m colcon test --base-paths "${sources[@]}" --packages-select "${packages[@]}" \
    --event-handlers console_direct+ --return-code-on-test-failure
  if [[ $chapter == 20 || $chapter == 21 || $chapter == 22 || $chapter == 23 || $chapter == 24 ]]; then
    for package in "${packages[@]}"; do
      python3 -m colcon test-result --test-result-base "build/$package" --verbose
    done
  else
    python3 -m colcon test-result --verbose
  fi
fi
mkdir -p "$env_dir"
install -m 0755 "$root/course_support/k3_com260_kit/ide/gdb.bash" "$env_dir/gdb.bash"
cat >"$env_dir/env.bash" <<'EOF'
source /opt/ros/humble/setup.bash
source "$HOME/ros2_course_com260_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
EOF
if [[ $chapter == 09 || $chapter == 10 ]]; then
  cat >"$env_dir/env.bash" <<'EOF'
source /opt/ros/humble/setup.bash
if [[ -r "$HOME/ros2_course_com260_ch09_ch10_deps_ws/install/setup.bash" ]]; then
  source "$HOME/ros2_course_com260_ch09_ch10_deps_ws/install/setup.bash"
fi
source "$HOME/ros2_course_com260_ch09_ch10_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
EOF
fi
if [[ $chapter == 16 || $chapter == 17 ]]; then
  cat >"$env_dir/env.bash" <<'EOF'
source /opt/ros/humble/setup.bash
source "$HOME/ros2_course_com260_ch09_ch10_deps_ws/install/setup.bash"
source "$HOME/ros2_course_com260_ch16_ch17_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
EOF
  printf 'export ROS_DOMAIN_ID=%q\n' "${ROS_DOMAIN_ID:-0}" >>"$env_dir/env.bash"
  if [[ -n ${CYCLONEDDS_URI:-} ]]; then
    printf 'export CYCLONEDDS_URI=%q\n' "$CYCLONEDDS_URI" >>"$env_dir/env.bash"
  fi
fi
if [[ $chapter == 18 || $chapter == 19 ]]; then
  cat >"$env_dir/env.bash" <<'EOF'
source /opt/ros/humble/setup.bash
source "$HOME/ros2_course_com260_ch09_ch10_deps_ws/install/setup.bash"
source "$HOME/ros2_course_com260_ch18_ch19_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
EOF
  printf 'export ROS_DOMAIN_ID=%q\n' "${ROS_DOMAIN_ID:-0}" >>"$env_dir/env.bash"
  if [[ -n ${CYCLONEDDS_URI:-} ]]; then
    printf 'export CYCLONEDDS_URI=%q\n' "$CYCLONEDDS_URI" >>"$env_dir/env.bash"
  fi
fi
if [[ $chapter == 20 || $chapter == 21 ]]; then
  cat >"$env_dir/env.bash" <<'EOF'
source /opt/ros/humble/setup.bash
source "$HOME/ros2_course_com260_ch09_ch10_deps_ws/install/setup.bash"
source "$HOME/ros2_course_com260_ch20_ch21_ws/install/setup.bash"
if [[ -r "$HOME/ros2_course_com260_ch21_slam/env.bash" ]]; then
  source "$HOME/ros2_course_com260_ch21_slam/env.bash"
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
EOF
  printf 'export ROS_DOMAIN_ID=%q\n' "${ROS_DOMAIN_ID:-0}" >>"$env_dir/env.bash"
  if [[ -n ${CYCLONEDDS_URI:-} ]]; then
    printf 'export CYCLONEDDS_URI=%q\n' "$CYCLONEDDS_URI" >>"$env_dir/env.bash"
  fi
  cat >"$env_dir/gdb.bash" <<'EOF'
#!/usr/bin/env bash
set -e
source "$(dirname "${BASH_SOURCE[0]}")/env.bash"
exec /usr/bin/gdb "$@"
EOF
fi
if [[ $chapter == 22 || $chapter == 23 ]]; then
  cat >"$env_dir/env.bash" <<'EOF'
source /opt/ros/humble/setup.bash
source "$HOME/ros2_course_com260_ch09_ch10_deps_ws/install/setup.bash"
source "$HOME/ros2_course_com260_ch22_ch23_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
export ROS_DOMAIN_ID=222
EOF
  if [[ -n ${CYCLONEDDS_URI:-} ]]; then
    printf 'export CYCLONEDDS_URI=%q\n' "$CYCLONEDDS_URI" >>"$env_dir/env.bash"
  fi
fi
if [[ $chapter == 24 || $chapter == 25 ]]; then
  cat >"$env_dir/env.bash" <<'EOF'
source /opt/ros/humble/setup.bash
source "$HOME/ros2_course_com260_ch24_ch25_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
export ROS_DOMAIN_ID=224
export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>100</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
if [[ -r "$HOME/.config/ros2-course-com260-ch24-ch25/dds.bash" ]]; then
  source "$HOME/.config/ros2-course-com260-ch24-ch25/dds.bash"
fi
EOF
fi
if [[ $chapter == 26 || $chapter == 27 ]]; then
  cat >"$env_dir/env.bash" <<'EOF'
source "$HOME/ros2_course_com260_ch26_ch27_deps/env.bash"
source "$HOME/ros2_course_com260_ch26_ch27_ws/install/setup.bash"
source "$HOME/.config/ros2-course-com260-ch26-ch27/dds.bash"
EOF
fi
if [[ $chapter == 28 || $chapter == 29 ]]; then
  cat >"$env_dir/env.bash" <<'EOF'
source "$HOME/ros2_course_com260_ch26_ch27_deps/env.bash"
source "$HOME/ros2_course_com260_ch28_ch29_ws/install/setup.bash"
source "$HOME/.config/ros2-course-com260-ch26-ch27/dds.bash"
EOF
fi
if [[ $chapter == 3[012] ]]; then
  cat >"$env_dir/env.bash" <<'EOF'
source /opt/ros/humble/setup.bash
deps="$HOME/ros2_course_com260_ch30_ch32_deps/root"
if [[ -d "$deps/opt/ros/humble" ]]; then
  export AMENT_PREFIX_PATH="$deps/opt/ros/humble:$AMENT_PREFIX_PATH"
  export CMAKE_PREFIX_PATH="$deps/opt/ros/humble:$CMAKE_PREFIX_PATH"
  export LD_LIBRARY_PATH="$deps/opt/ros/humble/lib:$deps/usr/lib/riscv64-linux-gnu:$LD_LIBRARY_PATH"
  export PYTHONPATH="$deps/opt/ros/humble/lib/python3/dist-packages:$PYTHONPATH"
fi
if [[ -r "$HOME/.config/ros2-course-com260-ch28-ch29/env.bash" ]]; then
  source "$HOME/.config/ros2-course-com260-ch28-ch29/env.bash"
fi
source "$HOME/ros2_course_com260_ch30_ch32_ws/install/local_setup.bash"
source "$HOME/.config/ros2-course-com260-ch26-ch27/dds.bash"
EOF
fi
set +u
source "$env_dir/env.bash"
set -u
if [[ $chapter == 28 || $chapter == 29 ]]; then
  python3 - "$env_dir/moveit-client.yaml" <<'PYMODEL'
from pathlib import Path
import sys
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
arm = Path(get_package_share_directory("xarm_ros2_arm_only"))
config = Path(get_package_share_directory("xarm_moveit_config")) / "config"
parameters = {
    "robot_description": xacro.process_file(str(arm / "urdf/arm_only_xarm.urdf.xacro"),
        mappings={"use_ros2_control": "false"}).toxml(),
    "robot_description_semantic": (config / "xarm.srdf").read_text(),
    "robot_description_kinematics": {"xarm": {
        "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
        "kinematics_solver_timeout": 0.2}},
    "robot_description_planning": yaml.safe_load((arm / "config/arm_only_joint_limits.yaml").read_text()),
    "use_sim_time": True,
}
Path(sys.argv[1]).write_text(yaml.safe_dump({"/**": {"ros__parameters": parameters}}))
PYMODEL
fi
for package in "${packages[@]}"; do ros2 pkg prefix "$package"; done
if [[ $chapter == 01 ]]; then
  printf 'COM260_CH01_BUILD_TEST_EXIT=0\n'
elif [[ $chapter == 02 ]]; then
  printf 'COM260_CH02_BUILD_EXIT=0\n'
elif [[ $chapter == 03 ]]; then
  printf 'COM260_CH03_BUILD_TEST_EXIT=0\n'
else
  printf 'COM260_CH%s_BUILD_EXIT=0\n' "$chapter"
fi
printf 'Environment: source %s/env.bash\n' "$env_dir"
