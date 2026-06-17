from glob import glob
from setuptools import setup

package_name = "insta360_yolo_azimuth"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/launch", glob("launch/*.xml")),
        (f"share/{package_name}/docs", glob("docs/*.md")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="nvidia",
    maintainer_email="nvidia@example.com",
    description="TensorRT YOLO azimuth detector for Insta360 virtual cameras.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "yolo_azimuth_node = insta360_yolo_azimuth.yolo_azimuth_node:main",
            "echo_yolo_azimuth = insta360_yolo_azimuth.echo_azimuth:main",
        ],
    },
)
