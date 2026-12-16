from setuptools import setup, find_packages

setup(
    name="fpv_course46",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/fpv_course46"]),
        ("share/fpv_course46", ["package.xml"]),
        ("share/fpv_course46/config", ["config/variant46.json"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "flight_test = fpv_course46.main:main",
        "planner_demo = fpv_course46.demo:main",
    ]},
)
