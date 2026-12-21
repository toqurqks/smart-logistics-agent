from setuptools import find_packages, setup

package_name = "logistics_dobot"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools", "pyserial"],
    zip_safe=True,
    maintainer="김태수",
    maintainer_email="kim00566@naver.com",
    description="Dobot Magician Pick & Place ROS 2 Action Server for Smart Logistics Agent",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "dobot_action_server = logistics_dobot.dobot_action_server:main",
        ],
    },
)
