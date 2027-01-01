"""사람형 로봇의 시뮬레이션 모델. 바퀴로 다니고, 몸통 앞에 로봇 팔(Franka Panda)을, 머리에 앞을 내려다보는 깊이 센서를 달았다.

왜 사람 크기인가: 바닥 가까이의 LiDAR 하나로는 열린 찬장 문이나 늘어진 등처럼 사람 머리 높이에 있는 물건을 볼 수 없다.
시각장애인을 안내할 때 사람이 부딪히는 것은 바로 그런 물건이다. 키 1.55 m인 몸은 센서를 그 높이에 둘 수 있고, 식탁이나
작업대 위의 물건에도 팔이 닿는다.

좌표: 로봇 중심의 바닥이 원점, +x가 앞. 팔 받침은 ARM. 모양은 tools/make_robot.py, 팔 계산은 arm_body.py.
burger와 똑같이 /scan, /imu, /odom, /cmd_vel, /ground_truth 를 쓴다(LiDAR의 자리도 같다). 그래서 안전 감시와 스킬을 그대로 쓴다.
"""
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from .paths import meshes

RADIUS, HEIGHT = 0.22, 1.55
WHEEL_R, WHEEL_Y = 0.07, 0.17
ARM = (0.12, 0.0, 0.42)              # 팔 받침의 자리 (로봇 좌표)
DECK = (0.10, 0.18, 0.435)           # 받침 윗면, 팔 옆의 약통 자리 (윗면의 가운데). 테두리까지 몸의 반지름 + 2 cm 안에 들어온다
HEAD = (0.045, 0.0, 1.47)            # 머리 센서의 자리
HEAD_ROWS, HEAD_COLS = 25, 45        # 깊이 센서의 줄, 칸
HEAD_UP, HEAD_DOWN, HEAD_SIDE = math.radians(22), math.radians(62), math.radians(48)
# 팔 마디: 이름, 부모에서의 자리, 회전(wxyz), 관절 범위 (panda.xml과 같다)
R2 = math.sqrt(0.5)
CHAIN = [("link1", (0, 0, 0.333), (1, 0, 0, 0)), ("link2", (0, 0, 0), (R2, -R2, 0, 0)), ("link3", (0, -0.316, 0), (R2, R2, 0, 0)),
         ("link4", (0.0825, 0, 0), (R2, R2, 0, 0)), ("link5", (-0.0825, 0.384, 0), (R2, -R2, 0, 0)), ("link6", (0, 0, 0), (R2, R2, 0, 0)),
         ("link7", (0.088, 0, 0), (R2, R2, 0, 0))]
HAND = ((0, 0, 0.107), (0.9238795, 0, 0, -0.3826834))
FINGER_Z, TIP_Z = 0.0584, 0.103
HELD = ("cup", "medicine", "remote", "extinguisher")
UNDER = -1.5                         # 약통 자리가 비었을 때: 바닥 밑에 숨긴다
AWAY = -2.0                          # 손에 들지 않은 물건을 치워 두는 자리 [m] (손 좌표에서 -가 위쪽이라 머리 위). 멀리 두면 로봇이 돌 때 지렛대가 된다


def rot(q):
    w, x, y, z = np.array(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def rpy(R):
    return math.atan2(R[2, 1], R[2, 2]), math.asin(max(-1.0, min(1.0, -R[2, 0]))), math.atan2(R[1, 0], R[0, 0])


def pose(p, R):
    return " ".join(f"{v:.6f}" for v in (*p, *rpy(R)))


def looks(model):
    """panda.xml에서 마디별 보이는 메시와 색 {마디: [(파일, 'r g b')]}"""
    root = ET.parse(model / "panda.xml").getroot()
    colors = {m.get("name"): " ".join(m.get("rgba").split()[:3]) for m in root.iter("material") if m.get("rgba")}
    files = {(m.get("name") or Path(m.get("file")).stem): m.get("file") for m in root.iter("mesh") if m.get("file")}
    return {b.get("name"): [(files[g.get("mesh")], colors.get(g.get("material"), "0.9 0.9 0.9")) for g in b.findall("geom") if g.get("class") == "visual"]
            for b in root.iter("body")}


def _mesh(name, uri, color=None, at="0 0 0 0 0 0"):
    m = f"<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse><specular>0.2 0.2 0.2 1</specular></material>" if color else ""
    return f"<visual name='{name}'><pose>{at}</pose><geometry><mesh><uri>file://{uri}</uri></mesh></geometry>{m}</visual>"


def _light(name, at, inside, mass=0.001):
    """팔의 마디: 보이기만 한다. 무게는 아주 작고 중력을 받지 않는다(힘은 MuJoCo가 계산한다).
    무게, 관성, 감쇠의 짝은 시험으로 골랐다(2026-12-31, 달리고 돌며 팔을 움직이기 20초): 0.001 kg, 2e-4, 0.01이면 손 위치 오차
    평균 3 mm. 0.03 kg, 감쇠 0.05이면 로봇이 튕겨 나갔고, 관성이 1e-5이면 팔이 흔들렸다."""
    i = 2e-4
    return (f"<link name='{name}'><pose>{at}</pose><gravity>0</gravity><inertial><mass>{mass}</mass><inertia><ixx>{i}</ixx><iyy>{i}</iyy><izz>{i}</izz>"
            f"<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>{inside}</link>")


def _joint(name, kind, parent, child, axis="0 0 1"):
    return (f"<joint name='{name}' type='{kind}'><parent>{parent}</parent><child>{child}</child><axis><xyz>{axis}</xyz>"
            "<limit><lower>-1e6</lower><upper>1e6</upper></limit><dynamics><damping>0.01</damping><friction>0.0</friction></dynamics></axis></joint>")


def arm_parts(model):
    """팔 마디, 손가락, 손에 든 물건의 링크와 관절. 관절 값은 /arm/joints 로 받는다."""
    look, out = looks(model), []
    assets, mine = model / "assets", meshes()
    vis = {k: "".join(_mesh(f"{k}_{i}", assets / f, c) for i, (f, c) in enumerate(v)) for k, v in look.items() if k}
    p, R = np.array(ARM, float), np.eye(3)
    out.append("<visual_base>" + "".join(_mesh(f"arm0_{i}", assets / f, c, pose(p, R)) for i, (f, c) in enumerate(look["link0"])) + "</visual_base>")
    parent = "base_link"
    for name, dp, dq in CHAIN:
        p, R = p + R @ np.array(dp, float), R @ rot(dq)
        out += [_light("arm_" + name, pose(p, R), vis[name]), _joint("arm_" + name.replace("link", "joint"), "revolute", parent, "arm_" + name)]
        parent = "arm_" + name
    p, R = p + R @ np.array(HAND[0]), R @ rot(HAND[1])
    out += [_light("arm_hand", pose(p, R), vis["hand"]),
            f"<joint name='arm_hand_joint' type='fixed'><parent>{parent}</parent><child>arm_hand</child></joint>"]
    f = p + R @ np.array([0, 0, FINGER_Z])
    for side, turn in (("left", np.eye(3)), ("right", np.diag([-1.0, -1, 1]))):
        out += [_light(f"arm_{side}_finger", pose(f, R @ turn), vis[f"{side}_finger"]),
                _joint(f"arm_{side}_finger_joint", "prismatic", "arm_hand", f"arm_{side}_finger", "0 1 0")]
    from .arm_items import SHAPES
    tip = p + R @ np.array([0, 0, TIP_Z])
    flip = R @ np.diag([1.0, -1, -1])                  # 손끝이 아래를 볼 때 물건의 위가 하늘을 본다
    for name in HELD:
        s = SHAPES[name]
        at = pose((0, 0, -s["grasp"]), np.eye(3))      # 집은 자리에서 물건 가운데까지
        if name == "extinguisher":
            v = _mesh("v", mine / "extinguisher.obj")
        else:
            g = (f"<cylinder><radius>{s['size'][0]}</radius><length>{2 * s['size'][1]}</length></cylinder>" if s["type"] == "cylinder"
                 else f"<box><size>{' '.join(str(2 * v) for v in s['size'])}</size></box>")
            v = f"<visual name='v'><pose>{at}</pose><geometry>{g}</geometry><material><ambient>{s['rgb']} 1</ambient><diffuse>{s['rgb']} 1</diffuse></material></visual>"
        out += [_light("held_" + name, pose(tip, flip), v), _joint("held_" + name + "_joint", "prismatic", "arm_hand", "held_" + name, "0 0 1")]
    s = SHAPES["medicine"]                             # 약통 자리에 올려 둔 약통
    look = f"<material><ambient>{s['rgb']} 1</ambient><diffuse>{s['rgb']} 1</diffuse></material>"
    v = f"<visual name='v'><geometry><cylinder><radius>{s['size'][0]}</radius><length>{2 * s['size'][1]}</length></cylinder></geometry>{look}</visual>"
    out += [_light("deck_item", pose((DECK[0], DECK[1], DECK[2] + s["size"][1]), np.eye(3)), v), _joint("deck_item_joint", "prismatic", "base_link", "deck_item", "0 0 1")]
    return out


def deck_look():
    """약통 자리: 둥근 판과 낮은 테두리. 보이기만 한다"""
    teal = "<material><ambient>0.10 0.66 0.62 1</ambient><diffuse>0.10 0.66 0.62 1</diffuse></material>"
    out = f"<visual name='deck'><pose>{DECK[0]} {DECK[1]} {DECK[2] - 0.01} 0 0 0</pose><geometry><cylinder><radius>0.046</radius><length>0.02</length></cylinder></geometry>{teal}</visual>"
    for k in range(8):
        a = k * math.pi / 4
        out += (f"<visual name='deck_rim{k}'><pose>{DECK[0] + 0.045 * math.cos(a):.4f} {DECK[1] + 0.045 * math.sin(a):.4f} {DECK[2] + 0.008} 0 0 {a:.4f}</pose>"
                f"<geometry><box><size>0.006 0.040 0.016</size></box></geometry>{teal}</visual>")
    return out


JOINTS = [f"arm_joint{i}" for i in range(1, 8)] + ["arm_left_finger_joint", "arm_right_finger_joint"] + [f"held_{k}_joint" for k in HELD] + ["deck_item_joint"]


def human_sdf(model=None, mu=1.5, scan_sd=0.01, camera=False):
    """model: 내려받은 Panda 모델 폴더(없으면 팔 없이). camera: 머리 카메라 영상 /head/image_raw"""
    parts = arm_parts(Path(model)) if model else []
    base = next((p for p in parts if p.startswith("<visual_base>")), "").replace("<visual_base>", "").replace("</visual_base>", "")
    links = "".join(p for p in parts if not p.startswith("<visual_base>"))
    body = meshes() / "human.obj"
    contact = "<contact><ode><kp>1e6</kp><kd>100</kd><max_vel>0.05</max_vel><min_depth>0.001</min_depth></ode></contact>"

    def wheel(side, y):
        return f"""<link name='wheel_{side}_link'><pose>0 {y} {WHEEL_R} 0 0 0</pose>
<inertial><mass>0.8</mass><inertia><ixx>0.0012</ixx><iyy>0.002</iyy><izz>0.0012</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
<collision name='c'><pose>0 0 0 -1.5708 0 0</pose><geometry><cylinder><radius>{WHEEL_R}</radius><length>0.035</length></cylinder></geometry>
<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction>{contact}</surface></collision>
<visual name='v'><pose>0 0 0 -1.5708 0 0</pose><geometry><cylinder><radius>{WHEEL_R}</radius><length>0.035</length></cylinder></geometry>
<material><ambient>0.12 0.12 0.13 1</ambient><diffuse>0.12 0.12 0.13 1</diffuse></material></visual></link>
<joint name='wheel_{side}_joint' type='revolute'><parent>base_link</parent><child>wheel_{side}_link</child><axis><xyz>0 1 0</xyz></axis></joint>"""

    casters = "".join(f"<collision name='caster{i}'><pose>{x} 0 0.031 0 0 0</pose><geometry><sphere><radius>0.029</radius></sphere></geometry>"
                      f"<surface><friction><ode><mu>0.0</mu><mu2>0.0</mu2></ode></friction>{contact}</surface></collision>" for i, x in enumerate((0.165, -0.165)))
    cam = """<sensor name='face' type='camera'><pose>0.055 0 1.44 0 0.28 0</pose><update_rate>8</update_rate><always_on>1</always_on>
<camera><horizontal_fov>1.4</horizontal_fov><image><width>640</width><height>400</height><format>R8G8B8</format></image><clip><near>0.05</near><far>30</far></clip></camera>
<plugin name='face_ros' filename='libgazebo_ros_camera.so'><ros><namespace>/head</namespace></ros><camera_name>face</camera_name><frame_name>base_link</frame_name></plugin></sensor>""" if camera else ""
    return f"""<sdf version='1.6'><model name='human'>
<link name='base_footprint'/>
<link name='base_link'>
<inertial><pose>0 0 0.12 0 0 0</pose><mass>28</mass><inertia><ixx>0.9</ixx><iyy>0.9</iyy><izz>0.7</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
<collision name='base'><pose>0 0 0.095 0 0 0</pose><geometry><cylinder><radius>{RADIUS}</radius><length>0.11</length></cylinder></geometry></collision>
<collision name='lower'><pose>0 0 0.315 0 0 0</pose><geometry><cylinder><radius>0.21</radius><length>0.21</length></cylinder></geometry></collision>
<collision name='chest'><pose>-0.145 0 0.83 0 0 0</pose><geometry><box><size>0.12 0.34 0.8</size></box></geometry></collision>
<collision name='head'><pose>-0.08 0 1.425 0 0 0</pose><geometry><sphere><radius>0.125</radius></sphere></geometry></collision>
{casters}{_mesh('body', body)}{base}{deck_look() if links else ''}
<sensor name='head_depth' type='ray'><pose>{HEAD[0]} {HEAD[1]} {HEAD[2]} 0 0 0</pose><update_rate>8</update_rate><always_on>1</always_on>
<ray><scan><horizontal><samples>{HEAD_COLS}</samples><min_angle>{-HEAD_SIDE}</min_angle><max_angle>{HEAD_SIDE}</max_angle></horizontal>
<vertical><samples>{HEAD_ROWS}</samples><min_angle>{-HEAD_DOWN}</min_angle><max_angle>{HEAD_UP}</max_angle></vertical></scan>
<range><min>0.15</min><max>4.0</max></range><noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise></ray>
<plugin name='head_depth_ros' filename='libgazebo_ros_ray_sensor.so'><ros><remapping>~/out:=head_points</remapping></ros>
<output_type>sensor_msgs/PointCloud2</output_type><frame_name>head_link</frame_name></plugin></sensor>{cam}
</link>
<joint name='base_joint' type='fixed'><parent>base_footprint</parent><child>base_link</child></joint>
<link name='imu_link'><sensor name='tb3_imu' type='imu'><always_on>true</always_on><update_rate>200</update_rate><imu>
<angular_velocity>{''.join(f"<{a}><noise type='gaussian'><mean>0</mean><stddev>2e-4</stddev></noise></{a}>" for a in 'xyz')}</angular_velocity>
<linear_acceleration>{''.join(f"<{a}><noise type='gaussian'><mean>0</mean><stddev>1.7e-2</stddev></noise></{a}>" for a in 'xyz')}</linear_acceleration></imu>
<plugin name='imu_ros' filename='libgazebo_ros_imu_sensor.so'><ros><remapping>~/out:=imu</remapping></ros></plugin></sensor></link>
<joint name='imu_joint' type='fixed'><parent>base_link</parent><child>imu_link</child></joint>
<link name='base_scan'><sensor name='lds' type='ray'><always_on>true</always_on><pose>-0.032 0 0.182 0 0 0</pose><update_rate>8</update_rate>
<ray><scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>6.28</max_angle></horizontal></scan>
<range><min>0.12</min><max>3.5</max><resolution>0.015</resolution></range><noise><type>gaussian</type><mean>0</mean><stddev>{scan_sd}</stddev></noise></ray>
<plugin name='lds_ros' filename='libgazebo_ros_ray_sensor.so'><ros><remapping>~/out:=scan</remapping></ros>
<output_type>sensor_msgs/LaserScan</output_type><frame_name>base_scan</frame_name></plugin></sensor></link>
<joint name='lidar_joint' type='fixed'><parent>base_link</parent><child>base_scan</child></joint>
{wheel('left', WHEEL_Y)}{wheel('right', -WHEEL_Y)}
{links}
<plugin name='drive' filename='libgazebo_ros_diff_drive.so'><update_rate>30</update_rate>
<left_joint>wheel_left_joint</left_joint><right_joint>wheel_right_joint</right_joint>
<wheel_separation>{2 * WHEEL_Y}</wheel_separation><wheel_diameter>{2 * WHEEL_R}</wheel_diameter>
<max_wheel_torque>20</max_wheel_torque><max_wheel_acceleration>2.0</max_wheel_acceleration><command_topic>cmd_vel</command_topic>
<publish_odom>true</publish_odom><publish_odom_tf>true</publish_odom_tf><publish_wheel_tf>false</publish_wheel_tf><odometry_source>0</odometry_source>
<odometry_topic>odom</odometry_topic><odometry_frame>odom</odometry_frame><robot_base_frame>base_footprint</robot_base_frame></plugin>
<plugin name='wheels' filename='libgazebo_ros_joint_state_publisher.so'><ros><remapping>~/out:=joint_states</remapping></ros><update_rate>30</update_rate>
<joint_name>wheel_left_joint</joint_name><joint_name>wheel_right_joint</joint_name></plugin>
{"<plugin name='arm_joints' filename='libgazebo_ros_joint_pose_trajectory.so'><ros><remapping>set_joint_trajectory:=/arm/joints</remapping></ros><update_rate>50</update_rate></plugin>" if links else ""}
<plugin name='ground_truth' filename='libgazebo_ros_p3d.so'><ros><remapping>odom:=ground_truth</remapping></ros><frame_name>world</frame_name>
<body_name>base_footprint</body_name><update_rate>30</update_rate></plugin>
</model></sdf>"""


def plain(sdf):
    """플러그인을 뺀 모델 (사진 찍기용)"""
    return re.sub(r"<plugin.*?</plugin>", "", sdf, flags=re.S)
