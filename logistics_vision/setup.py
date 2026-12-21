from setuptools import find_packages, setup

package_name = "logistics_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="김태수",
    maintainer_email="kim00566@naver.com",
    description="RealSense D435i + YOLO 3D object detection node for Smart Logistics Agent",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "vision_node = logistics_vision.vision_node:main",
            "verify_camera_3d = logistics_vision.verify_camera_3d:main",
        ],
    },
)
