#!/usr/bin/env bash
set -Eeuo pipefail
trap 'printf "Error: chapter 24/25 command failed at line %s (exit %s).\n" "$LINENO" "$?" >&2' ERR
die() { printf 'Error: %s\n' "$*" >&2; exit 1; }
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
workspace="$HOME/ros2_course_com260_ch24_ch25_humble_ws"
image=localhost/ros2-course-com260:ch24-ch25
mode=${1:---help}
if [[ $mode == --help ]]; then
  echo 'Usage: x86-ch24-ch25.bash build-image | build | start-workspace RUN_ID | start-xarm RUN_ID [ARG ...] | start-joints RUN_ID | start-model RUN_ID PACKAGE LAUNCH [ARG ...] | start-burger RUN_ID | exec RUN_ID COMMAND [ARG ...] | stop RUN_ID'
  exit 0
fi
[[ $(uname -s) == Linux && $(uname -m) == x86_64 && $EUID -ne 0 ]] || die 'Run as the normal x86 Linux course user.'
[[ $(podman info --format '{{.Host.Security.Rootless}}') == true ]] || die 'Rootless Podman is required.'
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=224
export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>100</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
if [[ -r "$HOME/.config/ros2-course-com260-ch24-ch25/dds.bash" ]]; then
  source "$HOME/.config/ros2-course-com260-ch24-ch25/dds.bash"
fi
case "$mode" in
  build-image)
    [[ $# == 1 ]] || die 'Usage: build-image'
    podman image exists localhost/ros2-course-com260:ch22-ch23 || die 'Prepare the chapter 22/23 image first.'
    exec podman build --network host -t "$image" -f "$root/course_support/k3_com260_kit/containers/Containerfile.ch24-ch25" "$root/course_support/k3_com260_kit/containers" ;;
  build)
    [[ $# == 1 ]] || die 'Usage: build'
    [[ ! -e $workspace || -f "$workspace/.com260-ch24-ch25" ]] || die "Refusing unmarked workspace: $workspace"
    mkdir -p "$workspace"; touch "$workspace/.com260-ch24-ch25"
    exec podman run --rm --network none --cap-drop all --security-opt no-new-privileges \
      --volume "$root/src_k3_com260_kit:/course/src_k3_com260_kit:ro" \
      --volume "$root/src/xarm_description:/course/xarm_description:ro" \
      --volume "$root/src_k3_pico_itx/robot_sim_demo:/course/robot_sim_demo:ro" \
      --volume "$workspace:/workspace:rw" --workdir /workspace "$image" \
      bash -c 'set -e; source /opt/gz_ros2_control_ws/install/setup.bash; source /opt/trac_ik_ws/install/local_setup.bash
        sources=(/course/xarm_description /course/robot_sim_demo)
        for package in "$@"; do sources+=("/course/src_k3_com260_kit/$package"); done
        colcon build --base-paths "${sources[@]}" --executor sequential --event-handlers console_direct+ \
          --cmake-args -DCMAKE_BUILD_TYPE=Debug -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
        colcon test --base-paths "${sources[@]}" --packages-select arm_kinematics_cpp --return-code-on-test-failure --event-handlers console_direct+
        colcon test-result --test-result-base build/arm_kinematics_cpp --verbose' bash \
        arm_kinematics_cpp arm_joint_pub_lab arm_state_publisher arm_description my_arm_description mesh_tools_cpp xarm_ros2_arm_only ;;
  stop)
    [[ $# == 2 && "$2" =~ ^[[:alnum:]_-]+$ ]] || die 'Usage: stop RUN_ID'
    name="ros2-com260-$2"
    if ! podman container exists "$name"; then
      exec bash "$root/course_support/k3_com260_kit/scripts/x86-gazebo.bash" stop "$2"
    fi
    [[ $(podman inspect --format '{{index .Config.Labels "org.ros2-riscv.run-id"}}' "$name") == "$2" ]] || die 'RUN_ID label mismatch.'
    log=$(mktemp)
    trap 'rm -f "$log"' EXIT
    podman logs --follow "$name" >"$log" 2>&1 &
    reader=$!
    podman stop --time 30 "$name" >/dev/null
    wait "$reader" || true
    failures=$(grep -E 'Segmentation fault|process has died.*exit code|failed to terminate' "$log" | grep -v 'exit code -2,' || true)
    [[ -z $failures ]] || { printf '%s\n' "$failures" >&2; die 'A course process did not exit cleanly.'; }
    printf 'COM260_ARM_STOP_EXIT=0 RUN_ID=%s\n' "$2"
    exit 0 ;;
  exec)
    [[ $# -ge 3 && "$2" =~ ^[[:alnum:]_-]+$ ]] || die 'Usage: exec RUN_ID COMMAND [ARG ...]'
    run_id=$2; shift 2
    [[ $(podman inspect --format '{{index .Config.Labels "org.ros2-riscv.run-id"}}' "ros2-com260-$run_id") == "$run_id" ]] || die 'RUN_ID label mismatch.'
    terminal=(); if [[ -t 0 && -t 1 ]]; then terminal=(-it); fi
    exec podman exec "${terminal[@]}" "ros2-com260-$run_id" bash -c 'set -e; source /workspace/install/setup.bash; source /opt/rviz-close-fix/local_setup.bash; source /opt/moveit-close-fix/local_setup.bash; exec "$@"' bash "$@" ;;
  start-workspace|start-xarm|start-joints|start-model|start-burger) ;;
  *) die 'Unknown mode; see --help.' ;;
esac
[[ $# -ge 2 && "$2" =~ ^[[:alnum:]_-]+$ ]] || die 'A valid RUN_ID is required.'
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
  --volume "$root/course_support/k3_com260_kit/launch:/course-launch:ro" \
  --volume "$workspace:/workspace:rw" --workdir /workspace "$image" \
  bash -c 'set -e; source /workspace/install/setup.bash; source /opt/rviz-close-fix/local_setup.bash; source /opt/moveit-close-fix/local_setup.bash
    mode=$1; shift
    case "$mode" in
      start-workspace) trap "exit 0" INT TERM; sleep 7200 & wait; exit 0 ;;
      start-xarm) set -- xarm_ros2_arm_only arm_only.launch.py "$@" ;;
      start-joints) set -- /course-launch/arm_joint_display.launch.py ;;
      start-burger) set -- robot_sim_demo gazebo2.launch.py gui:=true rviz:=true drive:=false ;;
      start-model) [[ $# -ge 2 ]] || { echo "start-model requires PACKAGE LAUNCH" >&2; exit 2; } ;;
    esac
    exec ros2 launch "$@"' bash "$mode" "$@"
