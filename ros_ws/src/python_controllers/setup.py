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
            'pick_and_place = python_controllers.pick_and_place:main',
            'path_follower = python_controllers.path_follower:main',
            'small_tower = python_controllers.small_tower:main',
            'tall_tower = python_controllers.tall_tower:main',
            'IK_poses = python_controllers.IK_poses:main',
            'elbow_configs = python_controllers.elbow_configs:main',
            'workspace_cloud = python_controllers.workspace_cloud:main',
            'jacobian_velocity_control = python_controllers.jacobian_velocity_control:main',
            'teste_configurations_jacobian = python_controllers.teste_configurations_jacobian:main',
            'draw_traj = python_controllers.draw_traj:main',
            'path_laser = python_controllers.path_laser:main',
        ],
    },
)
