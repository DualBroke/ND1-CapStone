"""시뮬레이션 모델 만들기 (설계안 5.1): 원본은 건드리지 않고 사본을 조건별로 고쳐 쓴다.

robot_sdf(): TurtleBot3 burger 사본
  - 오도메트리를 바퀴 엔코더로 계산 (odometry_source 0). 기본값(1 = 월드 정답 위치)이면
    바퀴가 미끄러져도 오도메트리가 정답을 따라가서 미끄러짐을 감지할 수 없다. 실제 로봇도 엔코더다.
  - 정답 위치 /ground_truth (libgazebo_ros_p3d). 평가에만 쓰고 로봇의 판단에는 쓰지 않는다.
  - 바꿀 수 있는 것: 바퀴 마찰 mu, LiDAR 노이즈, 자이로 노이즈와 편향
world_sdf(): house 월드 사본 + /gazebo/set_entity_state (시나리오마다 로봇을 제자리로 옮길 때)
box_sdf(), patch_sdf(): 돌발 장애물 상자, 미끄러운 바닥 판
"""
import os
import xml.etree.ElementTree as ET
from pathlib import Path

CACHE = Path(os.environ.get("HOME_ROBOT_SIM_CACHE", Path.home() / ".cache" / "home_robot_sim"))
DEFAULT = {"mu": None, "scan_sd": None, "gyro_sd": None, "gyro_bias": None,
           "odom_source": 0, "ground_truth": True}


def _share(pkg):
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(pkg))


def _set(parent, tag, value):
    e = parent.find(tag)
    if e is None:
        e = ET.SubElement(parent, tag)
    e.text = str(value)


def robot_sdf(mu=None, scan_sd=None, gyro_sd=None, gyro_bias=None, odom_source=0,
              ground_truth=True, src=None, tray=False):
    """조건을 반영한 burger SDF 문자열. None이면 원본 값 그대로."""
    src = src or _share("turtlebot3_gazebo") / "models/turtlebot3_burger/model.sdf"
    root = ET.parse(src).getroot()
    model = root.find("model")
    for link in model.iter("link"):
        for col in link.findall("collision"):
            if col.get("name", "").startswith("wheel_") and mu is not None:
                ode = col.find("surface/friction/ode")
                _set(ode, "mu", mu)
                _set(ode, "mu2", mu)
        for sensor in link.findall("sensor"):
            if sensor.get("type") == "ray" and scan_sd is not None:
                _set(sensor.find("ray/noise"), "stddev", scan_sd)
            if sensor.get("type") == "imu":
                z = sensor.find("imu/angular_velocity/z/noise")
                if gyro_sd is not None:
                    _set(z, "stddev", gyro_sd)
                if gyro_bias is not None:            # Gazebo는 편향 부호를 무작위로 정한다
                    _set(z, "bias_mean", gyro_bias)
                    _set(z, "bias_stddev", 0.0)
    for plugin in model.findall("plugin"):
        if plugin.get("filename") == "libgazebo_ros_diff_drive.so":
            _set(plugin, "odometry_source", odom_source)
    if tray:                                         # 물건을 싣는 쟁반. 보이기만 하고 무게와 충돌은 없다
        base = next(k for k in model.iter("link") if k.get("name") == "base_link")
        for v in [_part("tray", _cyl(0.1, 0.006), "0 0 0.237 0 0 0", "0.35 0.55 0.75", False)] + [
                _part(f"post{i}", _cyl(0.004, 0.13), f"{x} {y} 0.17 0 0 0", "0.3 0.3 0.3", False)
                for i, (x, y) in enumerate([(0.04, 0.065), (0.04, -0.065), (-0.085, 0.05), (-0.085, -0.05)])]:
            base.append(ET.fromstring(v))
    if ground_truth:
        p = ET.SubElement(model, "plugin", name="ground_truth", filename="libgazebo_ros_p3d.so")
        ros = ET.SubElement(p, "ros")
        ET.SubElement(ros, "remapping").text = "odom:=ground_truth"
        _set(p, "frame_name", "world")
        _set(p, "body_name", "base_footprint")
        _set(p, "update_rate", 30)
    return ET.tostring(root, encoding="unicode")


def world_sdf(src=None):
    src = src or _share("turtlebot3_gazebo") / "worlds/turtlebot3_house.world"
    root = ET.parse(src).getroot()
    world = root.find("world")
    p = ET.SubElement(world, "plugin", name="gazebo_ros_state", filename="libgazebo_ros_state.so")
    ros = ET.SubElement(p, "ros")
    ET.SubElement(ros, "namespace").text = "/gazebo"
    _set(p, "update_rate", 10.0)
    return ET.tostring(root, encoding="unicode")


def write(name, text):
    CACHE.mkdir(parents=True, exist_ok=True)
    path = CACHE / name
    path.write_text(text, encoding="utf-8")
    return str(path)


def box_sdf(name, sx=0.3, sy=0.3, sz=0.4, static=True):
    """돌발 장애물(사람·상자 대신). static이면 로봇이 밀어도 움직이지 않는다."""
    return f"""<sdf version="1.6"><model name="{name}"><static>{1 if static else 0}</static>
<link name="link"><inertial><mass>5.0</mass></inertial>
<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
<material><ambient>0.8 0.3 0.1 1</ambient><diffuse>0.8 0.3 0.1 1</diffuse></material></visual>
</link></model></sdf>"""


ICE_THICK = 0.02


def ice_sdf(name, size=1.6, mu=0.02):
    return patch_sdf(name, size, size, mu, ICE_THICK)


def patch_sdf(name, sx=1.5, sy=1.0, mu=0.02, thick=ICE_THICK):
    """미끄러운 바닥 판. ODE는 두 면의 마찰 중 작은 값을 쓰므로 바퀴 mu가 커도 미끄러진다.
    두께 4 mm에서는 mu 0.002라도 2%만 미끄러졌다(tools/slip_probe.py). 바퀴가 원래 바닥에도 닿기 때문으로
    보인다. 20 mm에서는 99.7% 미끄러졌다."""
    return f"""<sdf version="1.6"><model name="{name}"><static>1</static>
<link name="link"><collision name="c"><geometry><box><size>{sx} {sy} {thick}</size></box></geometry>
<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction>
<contact><ode><kp>1e5</kp><kd>1</kd><min_depth>0.001</min_depth></ode></contact></surface></collision>
<visual name="v"><geometry><box><size>{sx} {sy} {thick}</size></box></geometry>
<material><ambient>0.2 0.5 0.9 1</ambient><diffuse>0.2 0.5 0.9 1</diffuse></material></visual>
</link></model></sdf>"""


def _part(name, shape, pose, color, solid=True):
    g = f"<geometry>{shape}</geometry>"
    return (f"<visual name='{name}_v'><pose>{pose}</pose>{g}<material><ambient>{color} 1</ambient>"
            f"<diffuse>{color} 1</diffuse></material></visual>"
            + (f"<collision name='{name}_c'><pose>{pose}</pose>{g}</collision>" if solid else ""))


def _static(name, parts):
    return (f"<sdf version='1.6'><model name='{name}'><static>1</static><link name='link'>"
            + "".join(parts) + "</link></model></sdf>")


def _cyl(r, h):
    return f"<cylinder><radius>{r}</radius><length>{h}</length></cylinder>"


def person_sdf(name):
    """키 1.5 m 사람 모형. 원점은 두 발 사이, +x를 본다. 다리만 부딪히는 모양으로 만든다(LiDAR에 보이는 부분)."""
    return _static(name, [
        _part("leg_l", _cyl(0.05, 0.7), "0 0.11 0.35 0 0 0", "0.15 0.2 0.4"),
        _part("leg_r", _cyl(0.05, 0.7), "0 -0.11 0.35 0 0 0", "0.15 0.2 0.4"),
        _part("body", "<box><size>0.2 0.38 0.55</size></box>", "0 0 0.97 0 0 0", "0.85 0.45 0.3", False),
        _part("head", "<sphere><radius>0.12</radius></sphere>", "0 0 1.38 0 0 0", "0.95 0.8 0.68", False)])


def bed_sdf(name):
    return _static(name, [_part("base", "<box><size>0.9 1.6 0.4</size></box>", "0 0 0.2 0 0 0", "0.75 0.8 0.9")])


def counter_sdf(name, sx, sy, h):
    """주방 작업대. 로봇의 LiDAR 높이(0.18 m)보다 높아 로봇이 볼 수 있다."""
    return _static(name, [_part("top", f"<box><size>{sx} {sy} {h}</size></box>", f"0 0 {h / 2} 0 0 0", "0.55 0.42 0.3")])


def item_sdf(name, item):
    s = item["size"]
    shape = _cyl(s[0], 2 * s[1]) if item["type"] == "cylinder" else f"<box><size>{2 * s[0]} {2 * s[1]} {2 * s[2]}</size></box>"
    return _static(name, [_part("item", shape, "0 0 0 0 0 0", item["rgb"], False)])


def arm_link_sdf(name, link, assets):
    """팔의 마디 하나 (보이기만 한다). 모양은 내려받은 Panda 모델 파일을 쓴다."""
    files = {"link5": ["link5_1.obj", "link5_2.obj"], "left_finger": ["finger_0.obj"], "right_finger": ["finger_0.obj"]}
    return _static(name, [_part(f"m{i}", f"<mesh><uri>file://{assets}/{f}</uri></mesh>", "0 0 0 0 0 0", "0.92 0.92 0.92", False)
                          for i, f in enumerate(files.get(link, [link + ".stl"]))])
