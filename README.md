<div align="center">

# HEXAPOD-6

### A 6-legged robot that walks, makes maps and finds its own way.

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-JAZZY-C6FF00?style=for-the-badge&labelColor=0a0a0c)
![ROS 2 Humble](https://img.shields.io/badge/ROS_2-HUMBLE-C6FF00?style=for-the-badge&labelColor=0a0a0c)
![Jetson Orin Nano](https://img.shields.io/badge/JETSON-ORIN_NANO-FF40A0?style=for-the-badge&labelColor=0a0a0c)
![STS3215](https://img.shields.io/badge/18x-STS3215_SERVOS-555?style=for-the-badge&labelColor=0a0a0c)

![Python](https://img.shields.io/badge/Python-0a0a0c?style=flat-square&logo=python&logoColor=3776AB)
![Docker](https://img.shields.io/badge/Docker-0a0a0c?style=flat-square&logo=docker&logoColor=2496ED)
![Nav2](https://img.shields.io/badge/Nav2-0a0a0c?style=flat-square&logo=ros&logoColor=white)
![STM32](https://img.shields.io/badge/STM32-0a0a0c?style=flat-square&logo=stmicroelectronics&logoColor=03234B)
![NVIDIA](https://img.shields.io/badge/NVIDIA-0a0a0c?style=flat-square&logo=nvidia&logoColor=76B900)

</div>

---

This is the code that runs my hexapod. It has 18 servos, a Jetson Orin Nano and a
lidar, and it's written in Python on ROS 2.

I wanted a robot where I can open any file, understand it and change it. So the
servo driver, the leg math, the walking and the calibration are all here, in plain
Python.

## What it can do

- **Walk** in two ways: tripod (fast, 3 legs at a time) and wave (slow and steady,
  one leg at a time)
- **Stay level** using the IMU
- **Make a map** of a room with the lidar
- **Drive to a point** on that map by itself
- **Walk in RViz or MuJoCo**, so you can try things without the robot

## What's inside

| Part | What I used |
| --- | --- |
| Computer | Jetson Orin Nano (JetPack 6) |
| Servos | 18x STS3215, the 7.4 V version |
| Servo board | SmartElex serial bus servo driver |
| Lidar | RPLidar A1M8 |
| IMU | MPU6050, under the body |
| Battery | Bonka 3S LiPo, 11.1 V, 4200 mAh, 35C |
| Servo power | XL4015 buck converter, 11.1 V down to 7.4 V |

The chassis is a kit body that I modified and 3D printed in 8 parts. It's about
219 x 134 mm without the legs. Each leg is 45 mm (coxa), 77.1 mm (femur) and
115.6 mm (tibia).

## How it works

```mermaid
flowchart LR
    CMD["cmd_vel<br/>teleop / Nav2"] --> GAIT
    IMU["mpu6050_driver<br/>IMU + leveling"] --> GAIT
    subgraph ROS["ROS 2 on Jetson Orin Nano"]
        GAIT["hexapod_control<br/>gait node"] --> KIN["hexapod_kinematics<br/>IK / FK + trajectories"]
        KIN --> DRV["sts3215_driver<br/>servo bus"]
    end
    DRV --> SERVOS["18x STS3215 servos"]
    LIDAR["RPLidar A1M8"] --> NAV["hexapod_navigation<br/>slam_toolbox + Nav2"]
    NAV --> CMD
```

You press a key, or Nav2 picks a direction. The gait code decides where each foot
should go, the leg math turns that into 18 joint angles, and the driver sends them
to the servos. This happens 50 times a second.

| Folder in `src` | What it does |
| --- | --- |
| `hexapod_kinematics` | Leg math and walking patterns. No ROS needed |
| `hexapod_control` | Walking, standing up, keyboard and calibration |
| `sts3215_driver` | Talks to the servos |
| `mpu6050_driver` | Reads the IMU |
| `hexapod_navigation` | Lidar, mapping and navigation |
| `hexapod_description` | The robot model for RViz |
| `hexapod_bringup` | Starts everything together |
| `hexapod_msgs` | The servo messages |

## Run it

It works on ROS 2 **Jazzy** and **Humble**. The easy way is Docker. JetPack 6 can't
run Jazzy directly, and Docker takes care of that.

**First time?** Follow the [first-time setup](#first-time-setup) below. The robot
has to be calibrated before it walks.

**First time only**

```bash
./run.sh check         # do all 18 servos answer?
./run.sh calibrate     # teach it its standing pose
```

**Just walk**

```bash
./run.sh walk          # terminal 1: stands up, wait for READY
./run.sh keys          # terminal 2: drive it
```

**Make a map**

```bash
./run.sh map           # terminal 1
./run.sh keys          # terminal 2: drive around the room
./run.sh save my_map   # terminal 3: save it when it looks good
```

**Let it drive itself**

```bash
./run.sh nav my_map    # terminal 1
./run.sh rviz          # in a second terminal
```

In RViz, show it where the robot is with "2D Pose Estimate", and pick where to go
with "2D Goal Pose".

**See it in RViz**

```bash
./run.sh rviz          # next to walk, map or nav: shows the running robot
./run.sh demo          # or without the robot: it walks on screen only
```

With `demo`, use `./run.sh keys` in a second terminal to drive it. RViz needs a
screen, so run these on the Jetson's desktop and not over SSH.

**Keys**

| Key | What it does |
| --- | --- |
| `w` `a` `s` `d` | Move |
| `q` `e` | Turn |
| `+` `-` | Faster / slower |
| `space` | Stop |

**Good to know**

- The first run builds everything, so it takes a while.
- To stop, press Ctrl+C in terminal 1 and run `./run.sh stop`. Hold the robot first,
  because it can drop.
- For Humble, put `DISTRO=humble` in front: `DISTRO=humble ./run.sh walk`
- Changed the code? Run `docker compose build` once.
- The container has full access to the Jetson's devices, so it can reach the servo
  board, lidar and IMU.

<details>
<summary><b>Without Docker</b></summary>

You need Humble on Ubuntu 22.04, or Jazzy on Ubuntu 24.04. Put this repo in
`~/hexapod_ws`, then:

```bash
cd ~/hexapod_ws
sudo apt update && rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
sudo usermod -aG dialout,i2c $USER   # log out and back in after this
```

```bash
# first time only
ros2 run hexapod_control servo_check
ros2 run hexapod_control calibrate

# terminal 1, pick one
ros2 launch hexapod_bringup hexapod.launch.py
ros2 launch hexapod_bringup hexapod.launch.py mode:=demo
ros2 launch hexapod_bringup hexapod.launch.py mode:=map
ros2 launch hexapod_bringup hexapod.launch.py mode:=nav map:=$HOME/my_map.yaml

# terminal 2
ros2 run hexapod_control keyboard_teleop

# terminal 3, to see the running robot in RViz
ros2 launch hexapod_description rviz.launch.py

# or to save a map
ros2 run nav2_map_server map_saver_cli -f ~/my_map --ros-args -p save_map_timeout:=10.0
```

</details>

<details>
<summary><b>RViz demo on a Mac</b></summary>

There's no official ROS 2 for the Mac, but [RoboStack](https://robostack.github.io)
has one. You need [Miniforge](https://conda-forge.org/download/) first.

```bash
mkdir -p ~/hexapod_ws && cd ~/hexapod_ws    # put this repo's files here
conda create -n ros -c conda-forge -c robostack-jazzy \
    ros-jazzy-ros-base ros-jazzy-rviz2 ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher ros-jazzy-tf-transformations \
    colcon-common-extensions compilers cmake ninja pyserial smbus2
conda activate ros
colcon build
source install/setup.zsh
ros2 launch hexapod_bringup hexapod.launch.py mode:=demo
```

In a second terminal, to drive it:

```bash
cd ~/hexapod_ws && conda activate ros && source install/setup.zsh
ros2 run hexapod_control keyboard_teleop
```

</details>

## First-time setup

Keep the robot propped up, feet off the ground, until the last step.

**1. Check the servos**

```bash
./run.sh check
```

All 18 should say `ok`, with about 7.4 V. If one doesn't answer, fix its wiring
before going on. The servo board should be `/dev/ttyACM0`. You can check with
`ls /dev/ttyACM*`.

**2. Check the IMU**

```bash
i2cdetect -y 2
```

You should see `68`. If it's on another bus, add that when you start:
`./run.sh walk i2c_bus:=1`

**3. Calibrate it**

```bash
./run.sh calibrate
```

This teaches the robot what its standing pose is. It won't walk until you've done
this. You need a box or some books about 73 mm high, and a ruler.

1. It checks that all 18 servos answer.
2. The servos turn off, so put the body on the box first. The bottom plate should be
   73 mm above the floor, and nothing should press on the IMU.
3. The first time, say `y` to checking the directions. You move each joint by hand,
   and it finds out which way each servo turns.
4. Set every leg pointing straight out, with the foot on the floor 130 mm out from
   the leg's first joint. Press Enter.
5. Look at the offsets. A few degrees is normal. If one says `large`, check that leg.
6. Say `y` to save.

It's saved in `src/hexapod_control/config/servo_config.yaml`, so you only do this
once. Do it again if you swap a servo or a leg part.

**4. Stand up**

Prop the robot up again, then:

```bash
./run.sh walk
```

It stands up slowly over 4 seconds. Watch every leg. If one looks a little off,
change its `offset_deg` in that file and start again, or calibrate again.

**5. Walk in the air**

Run `./run.sh keys` in a second terminal and try every direction. If it looks right,
put it on the floor.

If a joint still acts strangely, these help. Open a terminal with
`docker compose exec hexapod bash`, then use `ros2 run hexapod_control <tool>`:

| Tool | What it's for |
| --- | --- |
| `joint_jog` | Moves one joint, to find its direction and offset |
| `leg_angle_monitor` | Shows the real joint angles live |

How to use each one is written at the top of its file.

## Change how it walks

Add these after `./run.sh walk`, like `./run.sh walk gait:=wave`:

| Setting | What it does |
| --- | --- |
| `gait` | `tripod` or `wave` |
| `step_period_s` | Seconds for one full step cycle (default 1.0) |
| `leveling_enabled` | `false` turns off IMU leveling. Try this if the body wobbles |

Step height, stance height and stance width are at the top of `gait_node.py`.

## Try it without the robot

RViz only draws the robot. For real physics, there's a MuJoCo version that uses the
same walking code. It doesn't need ROS.

```bash
pip3 install mujoco
python3 sim/hexapod_sim.py                 # on a Mac: mjpython sim/hexapod_sim.py
python3 sim/hexapod_sim.py --gait wave --speed 0.03
python3 sim/hexapod_sim.py --headless      # no window
```

Both use the robot's CAD, which is in `src/hexapod_description/meshes`. The Jetson,
battery and boards are plain boxes, and the weights are estimates.

## Things I learned

- **Test the math before the motors.** I checked the leg math with numbers first (it's
  accurate to under 0.001 mm), so a bad leg meant wiring or calibration, not the code.
- **Look at live data instead of guessing.** Plotting the real joint angles showed me
  which problems were mechanical and which weren't.
- **Sometimes it's not your wiring.** One I2C bus on the Jetson was turned off in
  the system itself, and I only found it by going through the device tree.
- I also tried an STM32 as the bridge to the servos and IMU. This version doesn't
  need it.

## Use it

Take it, change it and use it for anything you want. The code is under the
MIT license. The CAD files aren't part of that, because the chassis started as a kit
and the lidar model isn't mine. Good places to start:

- put your own leg sizes in `geometry.py`, and in `hexapod.urdf.xacro` for RViz
- write a new walking pattern in `gait.py`, and try it in the simulation first
- add sensors or rough ground in `sim/robot_model.py`

---

<div align="center">

**Built by Deepak K**

</div>
