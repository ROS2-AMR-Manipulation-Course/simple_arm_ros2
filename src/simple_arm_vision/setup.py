from setuptools import setup

package_name = "simple_arm_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/vision.yaml"]),
        ("share/" + package_name + "/launch", ["launch/vision.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="simple_arm",
    maintainer_email="none@example.com",
    description="ArUco cube detection for the simple arm",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "aruco_detector = simple_arm_vision.aruco_detector:main",
            "check_vision = simple_arm_vision.check_vision:main",
            "pick_cube = simple_arm_vision.pick_cube:main",
            "check_pick = simple_arm_vision.check_pick:main",
        ],
    },
)
