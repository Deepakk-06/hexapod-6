"""Builds the MuJoCo model of the hexapod from the sizes in geometry.py and the CAD.

The Jetson, battery and boards are plain boxes in approximate positions. All
weights are estimates.
"""
from math import degrees
from pathlib import Path

import mujoco

from hexapod_kinematics import geometry as geo

MESH_DIR = Path(__file__).parents[1] / 'src' / 'hexapod_description' / 'meshes'
FOOT_SIZE = 0.008  # m

WHITE = '0.93 0.93 0.93 1'
ORANGE = '0.96 0.42 0.12 1'
BLACK = '0.1 0.1 0.11 1'

ROBOT_XML = """
<mujoco model="hexapod">
  <compiler angle="degree"/>
  <option timestep="0.002"/>
  <visual><headlight ambient="0.4 0.4 0.4" diffuse="0.3 0.3 0.3"/></visual>
  <default>
    <joint damping="0.3" armature="0.01"/>
    <geom contype="0" conaffinity="0"/>
    <position kp="40" forcerange="-2.9 2.9"/>
    <!-- "weight" shapes carry the mass and are hidden. The CAD is only for looks -->
    <default class="weight"><geom group="3"/></default>
    <default class="look"><geom mass="0"/></default>
    <default class="foot">
      <geom type="sphere" size="{foot}" mass="0.01" friction="1.2"
            contype="1" conaffinity="1" group="3"/>
    </default>
  </default>
  <asset>
    <texture type="skybox" builtin="flat" rgb1="1 1 1" rgb2="1 1 1" width="8" height="8"/>
    <texture name="grid" type="2d" builtin="checker" width="300" height="300"
             rgb1="0.72 0.74 0.78" rgb2="0.64 0.66 0.7"/>
    <material name="grid" texture="grid" texrepeat="20 20"/>
    {meshes}
  </asset>
  <worldbody>
    <geom type="plane" size="5 5 0.1" material="grid" contype="1" conaffinity="1"/>
    <body name="body" pos="0 0 {height}">
      <freejoint/>
      <light mode="trackcom" pos="-0.3 -0.2 1.8" dir="0.16 0.11 -1" cutoff="80" exponent="1" diffuse="0.5 0.5 0.5"/>
      <camera name="follow" mode="trackcom" pos="0.55 -0.6 0.4" xyaxes="0.74 0.67 0 -0.3 0.33 0.9"/>
      <geom class="weight" type="box" size="0.11 0.045 0.002" pos="0.01 0 0" mass="0.3"/>
      <geom class="weight" type="box" size="0.11 0.045 0.002" pos="0.01 0 0.034" mass="0.3"/>
      <geom class="weight" type="box" size="0.03 0.02 0.01" pos="0.01 0 0.017" mass="0.6"/>
      {body_look}
      {parts}
      {legs}
    </body>
  </worldbody>
  <actuator>{motors}</actuator>
</mujoco>"""

# things bolted to the body
PARTS_XML = """
<geom name="battery" class="look" type="box" size="0.04 0.023 0.012" pos="0.034 0 0.0125" rgba="0.2 0.35 0.75 1"/>

<geom name="jetson" class="look" type="box" size="0.05 0.0395 0.001" pos="-0.029 0 0.043" rgba="0.1 0.4 0.2 1"/>
<geom class="look" type="box" size="0.03 0.024 0.007" pos="-0.029 0 0.051" rgba="0.16 0.16 0.17 1"/>
<geom class="look" type="cylinder" size="0.019 0.002" pos="-0.029 0 0.06" rgba="0.35 0.35 0.37 1"/>
<geom class="look" type="box" size="0.008 0.03 0.007" pos="-0.071 0 0.051" rgba="0.7 0.7 0.72 1"/>
<geom class="look" type="cylinder" size="0.0025 0.0035" pos="-0.073 0.034 0.0385" rgba="0.8 0.65 0.3 1"/>
<geom class="look" type="cylinder" size="0.0025 0.0035" pos="-0.073 -0.034 0.0385" rgba="0.8 0.65 0.3 1"/>
<geom class="look" type="cylinder" size="0.0025 0.0035" pos="0.015 0.034 0.0385" rgba="0.8 0.65 0.3 1"/>
<geom class="look" type="cylinder" size="0.0025 0.0035" pos="0.015 -0.034 0.0385" rgba="0.8 0.65 0.3 1"/>

<geom name="servo_board" class="look" type="box" size="0.018 0.021 0.0012" pos="0.064 0 0.036" rgba="0.1 0.25 0.6 1"/>
<geom class="look" type="box" size="0.006 0.014 0.004" pos="0.064 0 0.0412" rgba="0.95 0.95 0.95 1"/>

<!-- IMU, stuck under the body with a foam pad -->
<geom class="look" type="box" size="0.009 0.007 0.0015" pos="-0.035 0 -0.0015" rgba="0.1 0.1 0.11 1"/>
<geom name="imu" class="look" type="box" size="0.0105 0.008 0.0008" pos="-0.035 0 -0.0038" rgba="0.1 0.3 0.75 1"/>
<geom class="look" type="box" size="0.002 0.002 0.0005" pos="-0.035 0 -0.0051" rgba="0.05 0.05 0.05 1"/>
"""

LEG_XML = """
<body name="{leg}" pos="{x} {y} {z}" euler="0 0 {yaw}">
  {coxa_servo}
  <body>
    <joint name="{leg}_coxa" axis="0 0 1" range="-60 60"/>
    <geom class="weight" type="capsule" fromto="0 0 0 {l1} 0 0" size="0.008" mass="0.07"/>
    {coxa}
    <body pos="{l1} 0 0">
      <joint name="{leg}_femur" axis="0 -1 0" range="-90 100"/>
      <geom class="weight" type="capsule" fromto="0 0 0 {l2} 0 0" size="0.01" mass="0.12"/>
      {femur} {femur_servo}
      <body pos="{l2} 0 0">
        <joint name="{leg}_tibia" axis="0 1 0" range="-10 160"/>
        <geom class="weight" type="capsule" fromto="0 0 0 {l3} 0 0" size="0.007" mass="0.04"/>
        <geom name="{leg}_foot" class="foot" pos="{l3} 0 0"/>
        {tibia} {tibia_servo}
      </body>
    </body>
  </body>
</body>"""

BODY_PARTS = {
    'body': WHITE, 'top_plate': ORANGE,
    'lidar_base': BLACK, 'lidar_head': '0.17 0.17 0.18 1', 'lidar_metal': '0.8 0.8 0.82 1',
}

LEG_PARTS = {
    'coxa': ORANGE, 'femur': WHITE, 'tibia': ORANGE,
    'coxa_servo': BLACK, 'femur_servo': BLACK, 'tibia_servo': BLACK,
}

def mesh(name, color):
    return f'<geom class="look" type="mesh" mesh="{name}" rgba="{color}"/>'


def build_model(stance_height):
    meshes = body_look = ''
    for part, color in BODY_PARTS.items():
        meshes += f'<mesh name="{part}" file="{MESH_DIR}/{part}.stl"/>'
        body_look += mesh(part, color)
    for part in LEG_PARTS:
        # right legs are a mirror image of the left ones
        for side, mirror in ('L', 1), ('R', -1):
            meshes += (f'<mesh name="{side}_{part}" file="{MESH_DIR}/{part}.stl" '
                       f'scale="1 {mirror} 1"/>')

    legs = motors = ''
    for leg in geo.LEG_NAMES:
        x, y, z, yaw = geo.LEG_MOUNTS[leg]
        look = {part: mesh(f'{leg[0]}_{part}', color) for part, color in LEG_PARTS.items()}
        legs += LEG_XML.format(leg=leg, x=x / 1000, y=y / 1000, z=z / 1000, yaw=degrees(yaw),
                               l1=geo.L1_COXA / 1000, l2=geo.L2_FEMUR / 1000,
                               l3=geo.L3_TIBIA / 1000, **look)
        for joint in geo.JOINT_NAMES:
            motors += f'<position name="{leg}_{joint}" joint="{leg}_{joint}"/>'

    mount_z = geo.LEG_MOUNTS['LF'][2]
    return mujoco.MjModel.from_xml_string(ROBOT_XML.format(
        legs=legs, motors=motors, meshes=meshes, body_look=body_look, parts=PARTS_XML,
        height=(stance_height - mount_z) / 1000 + FOOT_SIZE, foot=FOOT_SIZE))
