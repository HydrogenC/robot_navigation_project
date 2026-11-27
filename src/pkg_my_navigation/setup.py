from setuptools import find_packages, setup

package_name = 'pkg_my_navigation'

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
    maintainer='x13989',
    maintainer_email='x13989@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'rl_train = pkg_my_navigation.rl_train:main',
            'bc_train = pkg_my_navigation.bc_train:main',
            'traj_recorder = pkg_my_navigation.traj_recorder:main',
            'patrol_publish = pkg_my_navigation.patrol_point_publisher:main',
            'navigation_controller = pkg_my_navigation.navigation_controller:main',
        ],
    },
)
