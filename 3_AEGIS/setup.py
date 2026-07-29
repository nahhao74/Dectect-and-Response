from glob import glob

from setuptools import find_packages, setup


setup(
    name="aegis_control",
    version="0.1.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/aegis_control"],
        ),
        ("share/aegis_control", ["package.xml"]),
        ("share/aegis_control/config", glob("config/current/*.yaml")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=False,
    maintainer="Tran Minh Cuong",
    maintainer_email="tmcuong0507@gmail.com",
    description="AEGIS HOVER compensation and safety core.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "aegis_shadow = aegis.runtime_node:main",
            "aegis_validate_shadow = aegis.shadow_validate:main",
        ],
    },
)
