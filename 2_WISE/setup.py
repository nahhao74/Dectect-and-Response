from setuptools import find_packages, setup


package_name = "wise_observer"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Tran Minh Cuong",
    maintainer_email="tmcuong0507@gmail.com",
    description="WISE HOVER disturbance observers in ROS 2 shadow mode.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "wise_accept_hover = wise.acceptance:main",
            "wise_tune_moving = wise.moving_replay:main",
            "wise_shadow = wise.runtime_node:main",
            "wise_soak = wise.soak_benchmark:main",
            "wise_validate_shadow = wise.shadow_validate:main",
        ],
    },
)
