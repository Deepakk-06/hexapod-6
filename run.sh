#!/bin/bash
# Run the robot in Docker.
cd "$(dirname "$0")" || exit 1

usage() {
    echo "first time only:"
    echo "  ./run.sh check         check all 18 servos (robot not running)"
    echo "  ./run.sh calibrate     teach it its standing pose"
    echo "terminal 1 (pick one):"
    echo "  ./run.sh walk          stand up and walk"
    echo "  ./run.sh map           walk and make a map"
    echo "  ./run.sh nav my_map    drive to goals on a saved map"
    echo "  ./run.sh demo          walk in RViz, no robot needed"
    echo "terminal 2:"
    echo "  ./run.sh keys          drive with the keyboard"
    echo "terminal 3:"
    echo "  ./run.sh save my_map   save the map"
    echo "other:"
    echo "  ./run.sh rviz          see the running robot in RViz"
    echo "  ./run.sh stop          shut everything down (hold the robot)"
    exit 1
}

# start the container if it isn't running, then run a command in it
in_robot() {
    docker compose up -d && docker compose exec hexapod bash -ic "$1"
}

name=$2
if [[ $1 == nav || $1 == save ]] && [[ ! $name =~ ^[A-Za-z0-9_-]+$ ]]; then
    echo "give the map a name, like: ./run.sh $1 my_map"
    exit 1
fi

if [[ $1 == demo || $1 == rviz ]]; then
    if [[ -z $DISPLAY ]]; then
        echo "RViz needs a screen. Run this on the Jetson's desktop, not over SSH."
        exit 1
    fi
    xhost +local: > /dev/null 2>&1   # let the container open a window
fi

launch="ros2 launch hexapod_bringup hexapod.launch.py"
case $1 in
    walk)  in_robot "$launch ${*:2}" ;;
    demo)  in_robot "$launch mode:=demo ${*:2}" ;;
    rviz)  in_robot "ros2 launch hexapod_description rviz.launch.py" ;;
    map)   in_robot "$launch mode:=map ${*:2}" ;;
    nav)   in_robot "$launch mode:=nav map:=/maps/$name.yaml ${*:3}" ;;
    keys)  in_robot "ros2 run hexapod_control keyboard_teleop" ;;
    save)  in_robot "ros2 run nav2_map_server map_saver_cli -f /maps/$name --ros-args -p save_map_timeout:=10.0" ;;
    check) in_robot "ros2 run hexapod_control servo_check /dev/ttyACM0" ;;
    calibrate) in_robot "ros2 run hexapod_control calibrate ${*:2}" ;;
    stop)  docker compose down ;;
    *)     usage ;;
esac
