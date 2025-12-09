from setuptools import find_packages, setup
from glob import glob

package_name = 'planning'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (('share/' + package_name + '/launch'), glob('launch/*.launch.py'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ee106a-tah',
    maintainer_email='danielmunicio360@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'main = planning.main:main',
            'main_npz = planning.main_npz:main',
            'tf = planning.static_tf_transform:main',
            'ik = planning.ik:main',
            'transform_cube_pose = planning.transform_cube_pose:main',
            'keyboard_controller = planning.keyboard_controller:main',
            'teleo_recorder = planning.teleo_recorder:main',
            'keyboard_teleop_only = planning.keyboard_teleop_only:main',
            'full_execute = planning.full_execute:main',
            'camera_detection = planning.camera_detection:main',
            'quest_teleop = planning.quest_teleop:main',
            'test_camera = planning.test_camera:main',
        ],
    },
)
