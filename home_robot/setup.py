from glob import glob
from os.path import isfile

from setuptools import setup

PKG = "home_robot"


def files(pattern):
    """있는 파일만. 코드에서 지운 파일의 링크가 빌드 폴더에 남아 있으면 colcon build가 실패한다"""
    return [f for f in glob(pattern) if isfile(f)]


setup(
    name=PKG,
    version="0.1.0",
    packages=[PKG],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PKG]),
        ("share/" + PKG, ["package.xml"]),
        ("share/" + PKG + "/launch", files("launch/*.launch.py")),
        ("share/" + PKG + "/config", files("config/*.*")),
        ("share/" + PKG + "/maps", files("maps/*.*")),
        ("share/" + PKG + "/web", files("web/*.*")),
        *[("share/" + PKG + "/" + d, files(d + "/*")) for d in ["worlds"] + glob("worlds/**/", recursive=True)],
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ND1 student",
    maintainer_email="student@example.com",
    description="ND1 capstone home service robot",
    license="MIT",
    entry_points={
        "console_scripts": [
            "agent_node = home_robot.agent_node:main",
            "safety_guard = home_robot.safety_guard:main",
            "command_input = home_robot.command_input:main",
            "explore_map = home_robot.explore_map:main",
            "reporter = home_robot.reporter:main",
            "speaker = home_robot.speaker:main",
            "arm_station = home_robot.arm_station:main",
            "arm_body = home_robot.arm_body_node:main",
            "fire_sim = home_robot.fire_sim:main",
            "person_sim = home_robot.person_sim:main",
            "person_keys = home_robot.person_keys:main",
            "monitor = home_robot.monitor:main",
            "stage = home_robot.stage:main",
        ],
    },
)
