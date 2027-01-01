"""설정 파일과 기록 폴더의 위치.

colcon build --symlink-install 이면 이 파일의 실제 위치는 캡스톤/home_robot/home_robot/ 이다.
  config : 캡스톤/home_robot/config
  logs   : 캡스톤/logs  (환경변수 CAPSTONE_LOG_DIR로 바꿀 수 있다)
"""
import os
from pathlib import Path

import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
SIM_CACHE = Path(os.environ.get("HOME_ROBOT_SIM_CACHE", Path.home() / ".cache" / "home_robot_sim"))


def config_dir() -> Path:
    d = PKG_ROOT / "config"
    if d.is_dir():
        return d
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("home_robot")) / "config"


def world_name() -> str:
    """지금 쓰는 집: house(TurtleBot3 기본 집) 또는 home(마당이 있는 집). 시뮬레이션을 켤 때 sim_models.use_world가 적어 둔다."""
    f = SIM_CACHE / "world.txt"
    return os.environ.get("CAPSTONE_WORLD") or (f.read_text().strip() if f.exists() else "house")


def robot_name() -> str:
    """지금 쓰는 로봇: burger, go2, human. 시뮬레이션을 켤 때 적어 둔다."""
    f = SIM_CACHE / "robot.txt"
    return os.environ.get("ROBOT") or (f.read_text().strip() if f.exists() else "burger")


def load_places(path=None, world=None) -> dict:
    """places.yaml. 지금 쓰는 집에만 있는 곳(worlds)을 더해 돌려준다"""
    d = yaml.safe_load(Path(path or config_dir() / "places.yaml").read_text(encoding="utf-8"))
    for group, more in ((d.pop("worlds", None) or {}).get(world or world_name()) or {}).items():
        d[group] = {**(d.get(group) or {}), **more}
    return d


def map_yaml(name=None) -> Path:
    return config_dir().parent / "maps" / f"{name or world_name()}.yaml"


def meshes() -> Path:
    """모양 파일 폴더. 로봇을 불러오는 spawn_entity.py가 한글이 든 경로('캡스톤')를 깨뜨리므로, 영어로만 된 바로가기의 경로를 준다."""
    real = config_dir().parent / "worlds/capstone_home/meshes"
    link = SIM_CACHE / "meshes"
    if not link.is_symlink() or os.readlink(link) != str(real):
        SIM_CACHE.mkdir(parents=True, exist_ok=True)
        link.unlink(missing_ok=True)
        link.symlink_to(real, target_is_directory=True)
    return link


def log_dir() -> Path:
    d = Path(os.environ.get("CAPSTONE_LOG_DIR", PKG_ROOT.parent / "logs"))
    d.mkdir(parents=True, exist_ok=True)
    return d
