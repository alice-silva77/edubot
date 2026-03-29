from setuptools import find_packages, setup

package_name = 'python_controllers'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='anton',
    maintainer_email='a.bredenbeck@tudelft.nl',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'example_pos_traj = python_controllers.example_pos_traj:main',
            'example_vel_traj = python_controllers.example_vel_traj:main',
            'circle_traj = python_controllers.circle_traj:main',
            'letter_a_traj = python_controllers.letter_a_traj:main',
            'pick_and_place = python_controllers.pick_and_place:main',
            'cube_stacker = python_controllers.cube_stacker:main',
            'path_follower = python_controllers.path_follower:main',
            'tower = python_controllers.tower:main',
            'double_tower = python_controllers.double_tower:main',
            'fast_tower = python_controllers.fast_tower:main',
            'tall_tower = python_controllers.tall_tower:main',
        ],
    },
)
