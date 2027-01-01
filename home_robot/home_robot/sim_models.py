"""시뮬레이션 모델 만들기 (설계안 5.1): 원본은 건드리지 않고 사본을 조건별로 고쳐 쓴다.

robot_sdf(): TurtleBot3 burger 사본
  - 오도메트리를 바퀴 엔코더로 계산 (odometry_source 0). 기본값(1 = 월드 정답 위치)이면
    바퀴가 미끄러져도 오도메트리가 정답을 따라가서 미끄러짐을 감지할 수 없다. 실제 로봇도 엔코더다.
  - 정답 위치 /ground_truth (libgazebo_ros_p3d). 평가에만 쓰고 로봇의 판단에는 쓰지 않는다.
  - 바꿀 수 있는 것: 바퀴 마찰 mu, LiDAR 노이즈, 자이로 노이즈와 편향
use_world(): 쓸 집을 고른다. house(TurtleBot3 기본 집) 또는 home(마당이 있는 집, tools/make_home.py)
world_sdf(): 월드 사본 + /gazebo/set_entity_state (시나리오마다 로봇을 제자리로 옮길 때)
box_sdf(), patch_sdf(): 돌발 장애물 상자, 미끄러운 바닥 판
"""
import os
import re
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

from .paths import SIM_CACHE as CACHE
from .paths import config_dir, map_yaml, meshes

FURNITURE = Path.home() / ".cache/aws_small_house/models"       # home 월드의 가구 모델 (tools/setup_home.sh)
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


def use_world(name, robot="burger"):
    """(월드 파일, 지도 파일). 다른 노드(도착 확인, 그래프)도 같은 지도를 쓰도록 이름을 적어 둔다."""
    worlds = config_dir().parent / "worlds"
    if name == "home":
        if not FURNITURE.is_dir():
            raise RuntimeError("home 월드의 가구 모델이 없다. 캡스톤 폴더에서 bash tools/setup_home.sh 를 한 번 실행한다.")
        old = os.environ.get("GAZEBO_MODEL_PATH", "").split(os.pathsep)
        os.environ["GAZEBO_MODEL_PATH"] = os.pathsep.join(dict.fromkeys(filter(None, [*old, str(worlds), str(FURNITURE)])))
        text = world_sdf(worlds / "home.world")
        if mu := os.environ.get("CAPSTONE_WET_MU"):                 # 화장실 바닥의 마찰을 바꿔 보는 실험용
            text = re.sub(r'(<collision name="wet">.*?<mu>)[^<]*(</mu><mu2>)[^<]*', rf"\g<1>{float(mu)}\g<2>{float(mu)}", text, flags=re.S)
    elif name == "house":
        text = world_sdf()
    else:
        raise RuntimeError(f"모르는 집: {name} (house, home 가운데 고른다)")
    write("world.txt", name)
    write("robot.txt", robot)
    # Nav2는 한글이 든 경로를 읽지 못한다(폴더 이름 '캡스톤'이 깨진다). 그래서 지도도 사본의 경로를 준다
    shutil.copy(map_yaml(name).with_suffix(".pgm"), CACHE / f"{name}.pgm")
    return write(f"{name}.world", text), write(f"{name}.yaml", map_yaml(name).read_text(encoding="utf-8"))


def sharpen_map(plan, boxes):
    """AMCL의 위치가 벽 쪽으로 10 cm쯤 쏠리던 것을 줄이려고 지도 사본을 고친다(2026-12-31 시험).
    boxes: 지도에 없지만 늘 있는 가구 [(x 최소, x 최대, y 최소, y 최대), ...]. 그려 넣지 않으면 벽으로 착각한다.
    벽과 가구는 겉면만 남기고 속은 '모름'으로 바꾼다. 속까지 막힘이면 측정점이 벽 속으로 들어가도 잘 맞는 것으로 쳐서, 위치가 벽 쪽으로 밀린다."""
    from .map_check import read_pgm
    info = yaml.safe_load(Path(plan).read_text(encoding="utf-8"))
    path = Path(plan).with_suffix(".pgm")
    g, res, (ox, oy) = read_pgm(path).copy(), info["resolution"], info["origin"][:2]
    for x0, x1, y0, y1 in boxes:
        h = g.shape[0]
        g[max(0, h - round((y1 - oy) / res)):h - round((y0 - oy) / res), round((x0 - ox) / res):round((x1 - ox) / res)] = 0
    full = np.pad(g < 90, 1, constant_values=True)
    inside = np.logical_and.reduce([np.roll(full, (j, i), (0, 1)) for j in (-1, 0, 1) for i in (-1, 0, 1)])[1:-1, 1:-1]
    g[inside] = 205
    path.write_bytes(b"P5\n%d %d\n255\n" % (g.shape[1], g.shape[0]) + g.tobytes())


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
    """키 1.5 m 사람 모형. 원점은 두 발 사이, +x를 본다. 다리는 LiDAR에, 몸통과 머리는 사람형 로봇의 머리 센서에 보인다."""
    mesh = meshes() / "person.obj"       # 겉모습은 tools/make_home.py가 만든다
    legs = "".join(f"<collision name='leg_{s}_c'><pose>0 {y} 0.35 0 0 0</pose><geometry>{_cyl(0.05, 0.7)}</geometry></collision>"
                   for s, y in (("l", 0.11), ("r", -0.11)))
    legs += f"<collision name='torso_c'><pose>0 0 1.0 0 0 0</pose><geometry>{_cyl(0.16, 0.6)}</geometry></collision>"
    legs += "<collision name='head_c'><pose>0 0 1.4 0 0 0</pose><geometry><sphere><radius>0.11</radius></sphere></geometry></collision>"
    return _static(name, [legs, f"<visual name='body_v'><geometry><mesh><uri>file://{mesh}</uri></mesh></geometry></visual>"])


def bed_sdf(name):
    """1인용 침대. 부딪히는 모양은 0.9 x 1.6 x 0.4 m 상자 하나이고 나머지는 꾸미기다. 머리는 -y 쪽."""
    def look(k, size, pose, color):
        return _part(k, f"<box><size>{size}</size></box>", pose, color, False)
    base = "<collision name='base_c'><pose>0 0 0.2 0 0 0</pose><geometry><box><size>0.9 1.6 0.4</size></box></geometry></collision>"
    return _static(name, [
        base, look("frame", "0.9 1.6 0.16", "0 0 0.16 0 0 0", "0.55 0.38 0.24"),
        look("head", "0.9 0.05 0.85", "0 -0.775 0.425 0 0 0", "0.50 0.34 0.21"),
        *[look(f"foot{i}", "0.07 0.07 0.1", f"{x} {y} 0.05 0 0 0", "0.45 0.3 0.19") for i, (x, y) in enumerate(((0.4, 0.75), (-0.4, 0.75), (0.4, -0.75), (-0.4, -0.75)))],
        look("mattress", "0.86 1.52 0.16", "0 0.02 0.32 0 0 0", "0.96 0.95 0.92"),
        look("quilt", "0.9 1.02 0.17", "0 0.28 0.325 0 0 0", "0.42 0.55 0.68"),
        look("fold", "0.905 0.16 0.175", "0 -0.27 0.326 0 0 0", "0.90 0.92 0.94"),
        look("pillow", "0.56 0.30 0.07", "0 -0.57 0.42 0.12 0 0", "1 1 0.98")])


def counter_sdf(name, sx, sy, h):
    """주방 작업대. 로봇의 LiDAR 높이(0.18 m)보다 높아 로봇이 볼 수 있다."""
    return _static(name, [_part("top", f"<box><size>{sx} {sy} {h}</size></box>", f"0 0 {h / 2} 0 0 0", "0.55 0.42 0.3")])


def station_sdf(name, kind, sx, sy, h):
    """사람형 로봇이 쓰는 받침: 주방 작업대(counter), 소화기 받침(stand)"""
    def look(k, size, pose, color):
        return _part(k, f"<box><size>{size}</size></box>", pose, color, False)
    solid = f"<collision name='c'><pose>0 0 {h / 2} 0 0 0</pose><geometry><box><size>{sx} {sy} {h}</size></box></geometry></collision>"
    if kind == "stand":
        return _static(name, [solid, look("box", f"{sx} {sy} {h - 0.02}", f"0 0 {(h - 0.02) / 2} 0 0 0", "0.93 0.93 0.91"),
                              look("top", f"{sx + 0.02} {sy + 0.02} 0.02", f"0 0 {h - 0.01} 0 0 0", "0.78 0.10 0.10"),
                              look("sign", "0.20 0.012 0.28", f"0 {-sy / 2 + 0.01} 1.15 0 0 0", "0.82 0.08 0.08"),
                              look("sign2", "0.05 0.016 0.15", f"0 {-sy / 2 + 0.01} 1.13 0 0 0", "1 1 1"), look("sign3", "0.09 0.016 0.03", f"0.01 {-sy / 2 + 0.01} 1.225 0 0 0", "1 1 1")])
    doors = [look(f"d{i}", f"{sx / 3 - 0.02} 0.012 {h - 0.16}", f"{(i - 1) * sx / 3} {sy / 2 + 0.006} {(h - 0.16) / 2 + 0.08} 0 0 0", "0.90 0.91 0.89") for i in range(3)]
    knobs = [look(f"k{i}", "0.12 0.02 0.012", f"{(i - 1) * sx / 3} {sy / 2 + 0.02} {h - 0.13} 0 0 0", "0.55 0.45 0.32") for i in range(3)]
    return _static(name, [solid, look("body", f"{sx} {sy - 0.01} {h - 0.03}", f"0 0 {(h - 0.03) / 2} 0 0 0", "0.80 0.82 0.80"),
                          look("top", f"{sx + 0.03} {sy + 0.03} 0.03", f"0 0.005 {h - 0.015} 0 0 0", "0.62 0.46 0.32"), *doors, *knobs])


def item_sdf(name, item):
    s = item["size"]
    if item["type"] == "extinguisher":
        mesh = meshes() / "extinguisher.obj"
        return _static(name, [f"<visual name='v'><geometry><mesh><uri>file://{mesh}</uri></mesh></geometry></visual>"])
    shape = _cyl(s[0], 2 * s[1]) if item["type"] == "cylinder" else f"<box><size>{2 * s[0]} {2 * s[1]} {2 * s[2]}</size></box>"
    return _static(name, [_part("item", shape, "0 0 0 0 0 0", item["rgb"], False)])


def arm_link_sdf(name, link, assets):
    """팔의 마디 하나 (보이기만 한다). 모양은 내려받은 Panda 모델 파일을 쓴다."""
    files = {"link5": ["link5_1.obj", "link5_2.obj"], "left_finger": ["finger_0.obj"], "right_finger": ["finger_0.obj"]}
    return _static(name, [_part(f"m{i}", f"<mesh><uri>file://{assets}/{f}</uri></mesh>", "0 0 0 0 0 0", "0.92 0.92 0.92", False)
                          for i, f in enumerate(files.get(link, [link + ".stl"]))])


def flame_sdf(name, shape, size):
    """불꽃. shape 0~2, size 높이 [m]. 스스로 빛나는 색으로 겹겹이 그린다. 부딪히는 모양은 없다"""
    d, out = meshes(), []
    for m, c, clear in (("outer", "1 0.30 0.03", 0.35), ("mid", "1 0.58 0.08", 0.15), ("core", "1 0.92 0.50", 0.0)):
        out.append(f"<visual name='{m}'><geometry><mesh><uri>file://{d}/flame{shape}_{m}.obj</uri><scale>{size * 0.9} {size * 0.9} {size}</scale></mesh></geometry>"
                   f"<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><emissive>{c} 1</emissive></material><transparency>{clear}</transparency><cast_shadows>0</cast_shadows></visual>")
    return _static(name, out)


def puff_sdf(name, r, color, clear):
    """연기나 소화 분말 한 덩이"""
    return _static(name, [f"<visual name='v'><geometry><sphere><radius>{r}</radius></sphere></geometry><material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse>"
                          f"<emissive>{color} 1</emissive></material><transparency>{clear}</transparency><cast_shadows>0</cast_shadows></visual>"])


def head_hazard_sdf(name, kind):
    """머리 높이의 장애물. LiDAR(바닥에서 0.18 m)에는 보이지 않는다. 원점은 바닥, 벽은 -y 쪽.
    cabinet: 벽에 달린 찬장의 열린 문(1.15~1.60 m), lamp: 낮게 달린 등(1.62~1.80 m, 숙이면 지나간다), shelf: 튀어나온 선반(1.25~1.45 m)"""
    box, wood, white = lambda s: f"<box><size>{s}</size></box>", "0.62 0.44 0.28", "0.94 0.94 0.92"      # noqa: E731
    if kind == "lamp":
        return _static(name, [_part("cord", _cyl(0.006, 0.5), "0 0 2.05 0 0 0", "0.2 0.2 0.2", False), _part("shade", _cyl(0.17, 0.16), "0 0 1.71 0 0 0", "0.93 0.72 0.30"),
                              _part("bulb", "<sphere><radius>0.06</radius></sphere>", "0 0 1.63 0 0 0", "1 0.96 0.8", False)])
    if kind == "shelf":
        return _static(name, [_part("board", box("0.7 0.42 0.04"), "0 0.21 1.28 0 0 0", wood), *[_part(f"book{i}", box(f"0.05 0.2 {0.2 - 0.02 * (i % 3)}"), f"{-0.2 + 0.07 * i} 0.2 {1.30 + (0.2 - 0.02 * (i % 3)) / 2} 0 0 0",
                              ("0.7 0.25 0.2", "0.2 0.4 0.6", "0.85 0.7 0.3")[i % 3]) for i in range(6)]])
    return _static(name, [_part("body", box("0.8 0.30 0.45"), "0 0.15 1.375 0 0 0", white), _part("door", box("0.025 0.42 0.45"), "0.39 0.51 1.375 0 0 0", wood),
                          _part("knob", "<sphere><radius>0.018</radius></sphere>", "0.36 0.68 1.25 0 0 0", "0.3 0.3 0.3", False)])
