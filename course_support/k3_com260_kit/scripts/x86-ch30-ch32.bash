#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
image=localhost/ros2-course-com260:ch30-ch32
name=ros2-com260-vision
data=$HOME/ros2_course_com260_ch30_ch32_humble_ws
arm=$HOME/ros2_course_com260_ch28_ch29_humble_ws
sim=$HOME/ros2_course_com260_ch20_ch21_humble_ws/install/robot_sim_demo
case "${1:-}" in
  build-image)
    cd "$root/course_support/k3_com260_kit/containers"
    exec podman build --network host -t "$image" -f Containerfile.ch30-ch32 . ;;
  start)
    source "$HOME/.config/ros2-course-com260-ch26-ch27/dds.bash"
    auth="/run/user/$(id -u)/gdm/Xauthority"
    DISPLAY=:1 XAUTHORITY="$auth" xdpyinfo >/dev/null
    [[ -r $arm/install/setup.bash ]] || { echo 'Build the chapter 28 xArm workspace first.' >&2; exit 1; }
    [[ -r $sim/share/robot_sim_demo/package.xml ]] || { echo 'Build the chapter 21 camera first.' >&2; exit 1; }
    mkdir -p "$data"
    exec podman run --rm -d --name "$name" --network host --ipc=host --cap-drop all --security-opt no-new-privileges \
      --label org.ros2-riscv.component=vision --env DISPLAY=:1 --env XAUTHORITY=/tmp/course.xauth \
      --env QT_X11_NO_MITSHM=1 --env RMW_IMPLEMENTATION --env ROS_LOCALHOST_ONLY \
      --env ROS_DOMAIN_ID --env CYCLONEDDS_URI --env LIBGL_ALWAYS_SOFTWARE=1 \
      -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$auth:/tmp/course.xauth:ro" \
      -v "$sim:/sim:ro" -v "$arm:/workspace:ro" -v "$data:/data" -v "$root/course_support/k3_com260_kit:/course:ro" \
      -w /data "$image" bash -c 'trap "exit 0" TERM INT; sleep infinity & wait' ;;
  exec|stop)
    [[ $(podman inspect --format '{{index .Config.Labels "org.ros2-riscv.component"}}' "$name") == vision ]] || exit 1
    if [[ $1 == stop ]]; then exec podman stop "$name"; fi
    shift
    terminal=()
    if [[ -t 0 && -t 1 ]]; then terminal=(-it); fi
    exec podman exec "${terminal[@]}" "$name" bash -c 'set -e
      source /workspace/install/setup.bash
      source /opt/rviz-close-fix/local_setup.bash
      source /opt/moveit-close-fix/local_setup.bash
      source /opt/moveit-scene-fix/local_setup.bash
      source /opt/ros-gz-close-fix/local_setup.bash
      source /opt/handeye/local_setup.bash
      source /sim/share/robot_sim_demo/local_setup.bash
      exec "$@"' bash "$@" ;;
  *) echo 'Usage: x86-ch30-ch32.bash build-image | start | exec COMMAND ... | stop' >&2; exit 1 ;;
esac
