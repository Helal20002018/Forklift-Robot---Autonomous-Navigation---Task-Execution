from setuptools import find_packages
from setuptools import setup

setup(
    name='behavior_tree_bot',
    version='1.0.0',
    packages=find_packages(
        include=('behavior_tree_bot', 'behavior_tree_bot.*')),
)
