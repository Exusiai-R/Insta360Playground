from setuptools import find_packages, setup

package_name = "insta360_apriltag_pose"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", [
            "config/tags.yaml",
            "config/virtual_camera_frames.yaml",
        ]),
        (f"share/{package_name}/launch", [
            "launch/six_camera_apriltag.launch.py",
            "launch/six_camera_apriltag.launch.xml",
        ]),
        (f"share/{package_name}/docs", ["docs/apriltag_pose.md"]),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="nvidia",
    maintainer_email="nvidia@example.com",
    description="Fuse AprilTag poses detected from Insta360 virtual pinhole cameras.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "tag_pose_fuser = insta360_apriltag_pose.tag_pose_fuser:main",
            "tag_preview_node = insta360_apriltag_pose.tag_preview_node:main",
        ],
    },
)
