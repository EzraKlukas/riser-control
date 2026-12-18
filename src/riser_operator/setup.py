from setuptools import setup

setup(
    name="riser_operator",
    version="0.1.0",
    packages=["riser_operator"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/riser_operator"]),
        ("share/riser_operator", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["operator = riser_operator.app:main"]},
)
