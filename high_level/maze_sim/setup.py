from setuptools import find_packages, setup
from glob import glob

package_name = 'maze_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name +'/launch',glob('launch/*.py')),
        ('share/'+ package_name + "/worlds",glob('worlds/*.sdf')),
        ('share/'+package_name+"/meshes",glob('meshes/*.glb')),
        ('share/'+package_name+"/config",glob('config/*.yaml')),
        ('share/'+package_name+"/urdf",glob('urdf/*.xacro'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='abdulrahman',
    maintainer_email='220931731+Abdulrahman-Mostafa53@users.noreply.github.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'wheel_setpoint_splitter = maze_sim.wheel_set_point_to_left_right:main',
        ],
    },
)
