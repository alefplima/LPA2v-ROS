"""lpa2v: núcleo LPA2v em Python puro.

Serve aos dois usos:
  pip install ./lpa2v_core          (fora do ROS)
  colcon build                      (pacote ament_python "lpa2v" do workspace ros2_ws)
"""
from setuptools import setup

setup(
    name="lpa2v",
    version="1.0.0",
    description="Lógica Paraconsistente Anotada de dois valores (LPA2v/PAL2v) para robótica e controle",
    author="Alessandro Ferreira Paz Lima",
    maintainer="Alessandro Ferreira Paz Lima",
    license="Apache-2.0",
    python_requires=">=3.8",
    packages=["lpa2v"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/lpa2v"]),
        ("share/lpa2v", ["package.xml"]),
    ],
    install_requires=[],
    zip_safe=True,
    tests_require=["pytest"],
)
