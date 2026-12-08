import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'final_project'

def package_files(directory):
    paths = []
    for (path, directories, filenames) in os.walk(directory):
        for filename in filenames:
            paths.append(os.path.join(path, filename))
    return paths

# pkg_tools 내부의 모든 파일 및 디렉터리 매핑
extra_files = []
for file in package_files('pkg_tools'):
    dest_dir = os.path.join('share', package_name, os.path.dirname(file))
    extra_files.append((dest_dir, [file]))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name), glob('*.perspective')),
    ] + extra_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jeong',
    maintainer_email='myjeong1852@gmail.com',
    description='Final project package for TurtleBot3 and OpenManipulator',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'core = final_project.core:main',
            'go_to_pose = final_project.go_to_pose:main',
            'moveit_py_demo =final_project.moveit_py_demo:main',
            'aruco_parking = final_project.aruco_parking:main',
            'aruco_tracker = final_project.aruco_tracker:main',
            'llm_cmd = final_project.llm_cmd:main'
        ],
    },
)
