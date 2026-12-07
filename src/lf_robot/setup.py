from glob import glob
from setuptools import setup

pkg = 'lf_robot'

setup(
    name=pkg,
    version='0.1.0',
    packages=[pkg],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        ('share/' + pkg + '/urdf', glob('urdf/*')),
        ('share/' + pkg + '/meshes', glob('meshes/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'ir_sensor_node = lf_robot.ir_sensor_node:main',
        'line_follower_node = lf_robot.line_follower_node:main',
    ]},
)
