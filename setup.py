from glob import glob

from setuptools import find_packages, setup

setup(
    name="bio_demo",
    version="0.1.0",
    package_dir={"": "src"},
    packages=find_packages("src"),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/bio_demo"]),
        ("share/bio_demo", ["package.xml"]),
        ("share/bio_demo/configs", glob("configs/*.yaml") + glob("configs/*.rviz")),
        ("share/bio_demo/maps", glob("maps/*")),
        ("share/bio_demo/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "ground_truth_localizer = plate_task.ros.ground_truth_localizer:main",
        "navigate = plate_task.ros.navigate_cli:main",
        "run_task = plate_task.ros.run_task:main",
        "preflight = plate_task.ros.preflight:main",
        "teleop = plate_task.ros.teleop:main",
        "run_scripted = plate_task.ros.run_scripted:main",
        "record = plate_task.ros.recorder:main",
    ]},
)
