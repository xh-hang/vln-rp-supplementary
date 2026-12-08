from setuptools import setup

setup(
    name="navcore",
    version="0.1.0",
    description="ROS-independent global-node + LLM navigation core",
    packages=["navcore"],
    install_requires=["numpy", "Pillow"],
    python_requires=">=3.9",
)
