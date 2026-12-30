"""설정 파일과 기록 폴더의 위치.

colcon build --symlink-install 이면 이 파일의 실제 위치는 캡스톤/home_robot/home_robot/ 이다.
  config : 캡스톤/home_robot/config
  logs   : 캡스톤/logs  (환경변수 CAPSTONE_LOG_DIR로 바꿀 수 있다)
"""
import os
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]


def config_dir() -> Path:
    d = PKG_ROOT / "config"
    if d.is_dir():
        return d
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("home_robot")) / "config"


def log_dir() -> Path:
    d = Path(os.environ.get("CAPSTONE_LOG_DIR", PKG_ROOT.parent / "logs"))
    d.mkdir(parents=True, exist_ok=True)
    return d
