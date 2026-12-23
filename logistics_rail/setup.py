from setuptools import find_packages, setup

package_name = "logistics_rail"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="김태수",
    maintainer_email="kim00566@naver.com",
    description="Conveyor Belt ROS 2 Action/Service/Topic Server for Smart Logistics Agent",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "rail_action_server = logistics_rail.rail_action_server:main",
        ],
    },
)
