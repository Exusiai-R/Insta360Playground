from setuptools import find_packages, setup

package_name = "insta360_calibration"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/docs", ["docs/charuco_calibration.md"]),
    ],
    install_requires=["setuptools", "PyYAML", "scipy"],
    zip_safe=True,
    maintainer="nvidia",
    maintainer_email="nvidia@example.com",
    description="Charuco calibration tools for Insta360 dual fisheye virtual camera tuning.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "make_charuco_board = insta360_calibration.make_charuco_board:main",
            "capture_charuco_frames = insta360_calibration.capture_charuco_frames:main",
            "calibrate_charuco = insta360_calibration.calibrate_charuco:main",
        ],
    },
)
