from setuptools import find_packages, setup

package_name = "logistics_turtlebot"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["tests"]),
    include_package_data=True,
    package_data={
        package_name: [
            "routes36/*",
            "routes36/outbound_trace/*",
            "routes36/outbound_trace/tracks/*",
            "routes36/remap36/*",
            "odom_amcl_kit/*",
            "odom_amcl_kit/maps/*",
        ],
    },
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="김태수",
    maintainer_email="kim00566@naver.com",
    description="TurtleBot3 Waffle Pi SLAM/Nav2 Action/Service Server for Smart Logistics Agent",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "turtlebot_action_server = logistics_turtlebot.turtlebot_action_server:main",
        ],
    },
)
