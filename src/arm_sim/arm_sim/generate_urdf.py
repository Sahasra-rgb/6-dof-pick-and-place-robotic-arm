"""Generate urdf/arm.urdf.xacro from the DH table in kinematics.py."""
import argparse, os
import numpy as np
from .kinematics import (DH, LIMITS, VEL_LIMIT, JOINT_NAMES, HOME, FINGER_NAMES, PALM_T, PALM_X,
                         PALM_W, FINGER_L, FINGER_T, FINGER_W, OPEN_HALF, GRIP_MAX, GRIP_VEL)

COLORS = ["orange", "grey", "orange", "grey", "orange", "grey"]


def _f(x): return f"{x:.6f}"


def _segment(v):
    v=np.array(v,float); L=np.linalg.norm(v)
    if L<1e-9: return None
    yaw=np.arctan2(v[1],v[0]); pitch=np.arctan2(np.hypot(v[0],v[1]),v[2])
    return L,v/2.0,(0.0,pitch,yaw)


def _inertial():
    return ('<inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="1.0"/>'
            '<inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>')


def build():
    n=len(DH); assert all(abs(row[3])<1e-12 for row in DH)
    o=['<?xml version="1.0"?>','<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="arm">',
       '  <!-- AUTO-GENERATED from arm_sim/kinematics.py DH table. Do not edit by hand. -->',
       '  <material name="orange"><color rgba="0.95 0.45 0.10 1"/></material>',
       '  <material name="grey"><color rgba="0.55 0.58 0.62 1"/></material>',
       '  <material name="dark"><color rgba="0.15 0.15 0.18 1"/></material>',
       '  <link name="world"/>',
       '  <joint name="world_fixed" type="fixed"><parent link="world"/><child link="base_link"/><origin xyz="0 0 0" rpy="0 0 0"/></joint>',
       '  <link name="base_link">']
    base_geo='<geometry><cylinder radius="0.10" length="0.05"/></geometry>'
    o += [f'    <visual><origin xyz="0 0 0.025" rpy="0 0 0"/>{base_geo}<material name="dark"/></visual>',
          f'    <collision><origin xyz="0 0 0.025" rpy="0 0 0"/>{base_geo}</collision>','    '+_inertial(),'  </link>']
    for i,(a,alpha,d,_) in enumerate(DH):
        o.append(f'  <link name="link{i+1}">')
        o.append('    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><sphere radius="0.045"/></geometry><material name="dark"/></visual>')
        seg=_segment((a,0.0,d))
        if seg:
            L,mid,rpy=seg; geo=f'<geometry><cylinder radius="0.03" length="{_f(L)}"/></geometry>'
            origin=f'<origin xyz="{_f(mid[0])} {_f(mid[1])} {_f(mid[2])}" rpy="{_f(rpy[0])} {_f(rpy[1])} {_f(rpy[2])}"/>'
            o += [f'    <visual>{origin}{geo}<material name="{COLORS[i%6]}"/></visual>',f'    <collision>{origin}{geo}</collision>']
        o += ['    '+_inertial(),'  </link>']
    for i in range(n):
        parent="base_link" if i==0 else f"link{i}"
        if i==0: xyz,rpy=(0,0,0),(0,0,0)
        else:
            a,alpha,d,_=DH[i-1]; xyz,rpy=(a,0,d),(alpha,0,0)
        lo,hi=LIMITS[i]
        o += [f'  <joint name="{JOINT_NAMES[i]}" type="revolute">',f'    <parent link="{parent}"/><child link="link{i+1}"/>',
              f'    <origin xyz="{_f(xyz[0])} {_f(xyz[1])} {_f(xyz[2])}" rpy="{_f(rpy[0])} {_f(rpy[1])} {_f(rpy[2])}"/>',
              '    <axis xyz="0 0 1"/>',f'    <limit lower="{_f(lo)}" upper="{_f(hi)}" effort="200" velocity="{_f(VEL_LIMIT)}"/>',
              '    <dynamics damping="1.0" friction="0.1"/>','  </joint>']
    a,alpha,d,_=DH[-1]
    o += ['  <link name="tool0"/>',f'  <joint name="tool_fixed" type="fixed"><parent link="link{n}"/><child link="tool0"/><origin xyz="{_f(a)} 0 {_f(d)}" rpy="{_f(alpha)} 0 0"/></joint>']
    small='<inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="0.1"/><inertia ixx="0.0001" ixy="0" ixz="0" iyy="0.0001" iyz="0" izz="0.0001"/></inertial>'
    palm=f'<geometry><box size="{_f(PALM_X)} {_f(PALM_W)} {_f(PALM_T)}"/></geometry>'
    o += ['  <link name="gripper_base">',f'    <visual><origin xyz="0 0 {_f(PALM_T/2)}" rpy="0 0 0"/>{palm}<material name="dark"/></visual>',
          f'    <collision><origin xyz="0 0 {_f(PALM_T/2)}" rpy="0 0 0"/>{palm}</collision>','    '+small,'  </link>',
          '  <joint name="gripper_fixed" type="fixed"><parent link="tool0"/><child link="gripper_base"/><origin xyz="0 0 0" rpy="0 0 0"/></joint>']
    finger=f'<geometry><box size="{_f(FINGER_W)} {_f(FINGER_T)} {_f(FINGER_L)}"/></geometry>'
    for name,side,axis in (("finger_left",+1,"0 -1 0"),("finger_right",-1,"0 1 0")):
        o += [f'  <link name="{name}">',f'    <visual><origin xyz="0 0 {_f(FINGER_L/2)}" rpy="0 0 0"/>{finger}<material name="grey"/></visual>',
              f'    <collision><origin xyz="0 0 {_f(FINGER_L/2)}" rpy="0 0 0"/>{finger}</collision>','    '+small,'  </link>',
              f'  <joint name="{name}_joint" type="prismatic">','    <parent link="gripper_base"/><child link="'+name+'"/>',
              f'    <origin xyz="0 {_f(side*(OPEN_HALF+FINGER_T/2))} {_f(PALM_T)}" rpy="0 0 0"/>',f'    <axis xyz="{axis}"/>',
              f'    <limit lower="0" upper="{_f(GRIP_MAX)}" effort="50" velocity="{_f(GRIP_VEL)}"/>','    <dynamics damping="1.0" friction="0.1"/>','  </joint>']
    o += ['  <ros2_control name="GazeboSimSystem" type="system">','    <hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>']
    for name,q0 in zip(JOINT_NAMES,HOME):
        o.append(f'    <joint name="{name}"><command_interface name="position"><param name="initial_value">{_f(q0)}</param></command_interface><state_interface name="position"><param name="initial_value">{_f(q0)}</param></state_interface><state_interface name="velocity"/></joint>')
    for name in FINGER_NAMES:
        o.append(f'    <joint name="{name}"><command_interface name="position"><param name="initial_value">0.0</param></command_interface><state_interface name="position"><param name="initial_value">0.0</param></state_interface><state_interface name="velocity"/></joint>')
    o += ['  </ros2_control>','  <gazebo>','    <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">',
          '      <parameters>$(find arm_sim)/config/controllers.yaml</parameters>','    </plugin>','  </gazebo>','</robot>']
    return "\n".join(o)+"\n"


def main():
    here=os.path.dirname(os.path.abspath(__file__)); default=os.path.join(here,"..","urdf","arm.urdf.xacro")
    ap=argparse.ArgumentParser(); ap.add_argument("--out",default=os.path.normpath(default)); args=ap.parse_args()
    with open(args.out,"w") as f: f.write(build())
    print("wrote",args.out)


if __name__=="__main__": main()
