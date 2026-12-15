#!/usr/bin/env bash
set -Eeuo pipefail
trap 'printf "Error: MoveIt course command failed at line %s (exit %s).\n" "$LINENO" "$?" >&2' ERR
die() { printf 'Error: %s\n' "$*" >&2; exit 1; }
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
workspace="$HOME/ros2_course_com260_ch28_ch29_humble_ws"
image=localhost/ros2-course-com260:ch28-ch29
mode=${1:---help}
if [[ $mode == --help ]]; then
  echo 'Usage: x86-ch28-ch29.bash build-image | build | start RUN_ID [gazebo:=true|false] | start-workspace RUN_ID | exec RUN_ID COMMAND [ARG ...] | stop RUN_ID'
  exit 0
fi
[[ $(uname -s) == Linux && $(uname -m) == x86_64 && $EUID -ne 0 ]] || die 'Run as the normal x86 Linux course user.'
[[ $(podman info --format '{{.Host.Security.Rootless}}') == true ]] || die 'Rootless Podman is required.'
if [[ $mode == build-image ]]; then
  [[ $# == 1 ]] || die 'Usage: build-image'
  podman image exists localhost/ros2-course-com260:ch24-ch25 || die 'Build the chapter 24/25 image first.'
  exec podman build --network host -t "$image" -f "$root/course_support/k3_com260_kit/containers/Containerfile.ch28-ch29" "$root/course_support/k3_com260_kit/containers"
fi
podman image exists "$image" || die 'Run build-image first.'
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=226
source "$HOME/.config/ros2-course-com260-ch26-ch27/dds.bash"
case "$mode" in
  build)
    [[ $# == 1 ]] || die 'Usage: build'
    [[ ! -e $workspace || -f "$workspace/.com260-ch28-ch29" ]] || die "Refusing unmarked workspace: $workspace"
    mkdir -p "$workspace"; touch "$workspace/.com260-ch28-ch29"
    exec podman run --rm --network none --cap-drop all --security-opt no-new-privileges \
      --volume "$root/src_k3_com260_kit:/course/src:ro" \
      --volume "$root/src/xarm_description:/course/xarm_description:ro" \
      --volume "$workspace:/workspace:rw" --workdir /workspace "$image" \
      bash -c 'set -e; source /opt/gz_ros2_control_ws/install/setup.bash; source /opt/trac_ik_ws/install/local_setup.bash
        sources=(/course/xarm_description)
        for package in "$@"; do sources+=("/course/src/$package"); done
        CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths "${sources[@]}" --executor sequential \
          --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Debug -DCMAKE_EXPORT_COMPILE_COMMANDS=ON' bash \
        xarm_ros2_arm_only xarm_moveit_config moveit_fk_ik_lab_cpp moveit_motion_lab_cpp moveit_basics_cpp moveit_planning_cpp moveit_cartesian_cpp moveit_cartesian_lab_cpp moveit_scene_cpp moveit_grasp_cpp moveit_pick_place_lab_cpp ;;
  stop)
    exec bash "$root/course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash" "$@" ;;
  exec)
    [[ $# -ge 3 && $2 =~ ^[[:alnum:]_-]+$ ]] || die 'Usage: exec RUN_ID COMMAND [ARG ...]'
    run_id=$2; shift 2
    [[ $(podman inspect --format '{{index .Config.Labels "org.ros2-riscv.run-id"}}' "ros2-com260-$run_id") == "$run_id" ]] || die 'RUN_ID label mismatch.'
    terminal=(); if [[ -t 0 && -t 1 ]]; then terminal=(-it); fi
    exec podman exec "${terminal[@]}" "ros2-com260-$run_id" bash -c 'set -e
      source /workspace/install/setup.bash; source /opt/rviz-close-fix/local_setup.bash
      source /opt/moveit-close-fix/local_setup.bash; source /opt/moveit-scene-fix/local_setup.bash; source /opt/ros-gz-close-fix/local_setup.bash; exec "$@"' bash "$@" ;;
  start|start-workspace) ;;
  *) die 'Unknown mode; see --help.' ;;
esac
[[ $# -ge 2 && $2 =~ ^[[:alnum:]_-]+$ ]] || die 'Usage: start RUN_ID [gazebo:=true|false]'
run_id=$2; shift 2
[[ -r "$workspace/install/setup.bash" ]] || die 'Run build first.'
[[ -z $(podman ps --filter label=org.ros2-riscv.component=chapter-gazebo --format '{{.Names}}') ]] || die 'Stop the other course simulation first.'
display=:1
auth_file="/run/user/$(id -u)/gdm/Xauthority"
[[ -r $auth_file ]] || die 'Log in to the x86 X11 desktop first.'
DISPLAY="$display" XAUTHORITY="$auth_file" xdpyinfo >/dev/null || die "Cannot access display $display."
render=(--env LIBGL_ALWAYS_SOFTWARE=1)
if [[ -r /dev/dri/renderD128 && -w /dev/dri/renderD128 ]]; then
  render=(--device /dev/dri --env LIBGL_ALWAYS_SOFTWARE=0)
fi
podman run --detach --rm --stop-signal SIGINT --name "ros2-com260-$run_id" --network host \
  --cap-drop all --security-opt no-new-privileges \
  --label org.ros2-riscv.component=chapter-gazebo --label "org.ros2-riscv.run-id=$run_id" \
  --env DISPLAY="$display" --env XAUTHORITY=/tmp/course.xauth --env QT_X11_NO_MITSHM=1 \
  --env RMW_IMPLEMENTATION --env ROS_LOCALHOST_ONLY --env ROS_DOMAIN_ID --env CYCLONEDDS_URI \
  --env GZ_PARTITION="$run_id" "${render[@]}" \
  --volume /tmp/.X11-unix:/tmp/.X11-unix:ro --volume "$auth_file:/tmp/course.xauth:ro" \
  --volume "$workspace:/workspace:rw" --workdir /workspace "$image" \
  bash -c 'set -e; source /workspace/install/setup.bash; source /opt/rviz-close-fix/local_setup.bash
    source /opt/moveit-close-fix/local_setup.bash; source /opt/moveit-scene-fix/local_setup.bash; source /opt/ros-gz-close-fix/local_setup.bash
    mode=$1; shift
    if [[ $mode == start-workspace ]]; then
      trap "exit 0" INT TERM; sleep 7200 & wait; exit 0
    fi
    rviz_config="$(ros2 pkg prefix moveit_scene_cpp)/share/moveit_scene_cpp/config/cartesian.rviz"
    exec ros2 launch xarm_moveit_config demo.launch.py "rviz_config:=$rviz_config" position_proportional_gain:=1.0 "$@"' bash "$mode" "$@"
