from glob import glob
import os
from setuptools import find_packages, setup

package_name = "aura_data_acquisition"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md", "SOURCE_POLICY.yaml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/scenarios", glob("scenarios/*.yaml")),
        ("share/" + package_name + "/docs", glob("docs/*.md")),
    ],
    scripts=[os.path.join("scripts", name) for name in [
        "run_aura_collection.sh",
        "resume_aura_collection.sh",
        "restore_normal_mode.sh",
        "check_aura_package.sh",
        "check_dependencies.sh",
        "start_shared_agent.sh",
        "start_vehicle.sh",
        "start_multivehicle_stack.sh",
        "stop_stack.sh",
        "diagnose_imu.sh",
    ]],
    install_requires=["setuptools", "PyYAML", "numpy"],
    tests_require=["pytest"],
    zip_safe=False,
    maintainer="Tran Minh Cuong",
    maintainer_email="tmcuong0507@gmail.com",
    description="AURA (Adaptive UAV Wind Recognition and Attenuation) wind-only dual-UAV collection for Sparrow 6CAM.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "aura_collect = aura_data_acquisition.orchestrator:main",
            "aura_preflight = aura_data_acquisition.preflight:main",
            "aura_merge = aura_data_acquisition.dataset_merge:main",
            "aura_validate = aura_data_acquisition.dataset_validate:main",
            "aura_status = aura_data_acquisition.status:main",
            "aura_build_scenarios = aura_data_acquisition.scenario_builder:main",
            "aura_self_check = aura_data_acquisition.self_check:main",
            "aura_restore_system = aura_data_acquisition.system_profile:main_restore",
            "aura_rebuild = aura_data_acquisition.rebuild:main",
            "prepare_worlds = aura_data_acquisition.world_tools:main_prepare",
            "check_world_equivalence = aura_data_acquisition.world_tools:main_check",
            "check_sensor_timestamps = aura_data_acquisition.timestamp_checker:main",
            "check_stack = aura_data_acquisition.stack_check:main",
            "collect_vehicle = aura_data_acquisition.collector:main",
            "aura_train_varx = aura.train_varx:main",
            "aura_evaluate_varx = aura.evaluate_varx:main",
            "aura_tune_detector = aura.tune_detector:main",
            "aura_validate_hover_shadow = aura.tune_detector:main_hover_shadow",
            "aura_validate_moving_shadow = aura.tune_detector:main_moving_shadow",
            "aura_hover_runtime = aura.runtime_node:main",
            "aura_moving_runtime = aura.moving_runtime_node:main",
            "aura_validate_moving_runtime = aura.moving_runtime_validate:main",
            "aura_runtime = aura.combined_runtime_node:main",
            "aura_validate_runtime = aura.combined_runtime_validate:main",
        ]
    },
)
