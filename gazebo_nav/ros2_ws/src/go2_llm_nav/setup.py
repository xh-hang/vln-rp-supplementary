from setuptools import find_packages, setup

package_name = "go2_llm_nav"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/nav_demo.launch.py"]),
        ("share/" + package_name + "/config", [
            "config/nav.yaml",
            "config/nav2_params.yaml",
        ]),
        ("share/" + package_name + "/urdf", ["urdf/probe_planar.urdf"]),
        (
            "share/" + package_name + "/maps",
            ["maps/occupancy.pgm", "maps/nav_occupancy.pgm", "maps/occupancy.yaml"],
        ),
        (
            "share/" + package_name + "/worlds",
            ["worlds/mp3d_8194nk5LbLH.world"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Claude Code",
    maintainer_email="noreply@anthropic.com",
    description="Global-node + DeepSeek instruction navigation in Gazebo",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "gt_odom = go2_llm_nav.gt_odom:main",
            "planner_node = go2_llm_nav.planner_node:main",
            "instruction_node = go2_llm_nav.instruction_node:main",
            "status_node = go2_llm_nav.status_node:main",
            "safety_guard = go2_llm_nav.safety_guard:main",
            "tf_map_odom = go2_llm_nav.tf_map_odom:main",
            "static_map_publisher = go2_llm_nav.static_map_publisher:main",
        ],
    },
)
