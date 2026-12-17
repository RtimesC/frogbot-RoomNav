from setuptools import setup

name = "roomnav_bridge"
setup(
    name=name,
    version="0.1.0",
    packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="sceneeeee",
    maintainer_email="140331691+sceneeeee@users.noreply.github.com",
    description="Read-only ROS 2 replay of verified RoomNav M4 episodes.",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
            "replay_m4 = roomnav_bridge.node:main",
            "video_m4 = roomnav_bridge.video:main",
        ]},
)
