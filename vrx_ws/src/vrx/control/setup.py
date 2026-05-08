from setuptools import find_packages, setup

package_name = 'control'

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
    maintainer='emenezes',
    maintainer_email='emenezes@mit.edu',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'open_loop = control.openLoop:main',
            'pid_surge = control.pid_surge:main',
            'pid_yaw = control.pid_yaw:main',      
            'pos_pid = control.pos_pid:main',
            'mini_pos_pid = control.pos_pid_mini:main',
            'boat_mpc = control.mpc:main',
            'pos_pid_test = control.pos_pid_test:main',
            'pos_pid_timer = control.pos_pid_timer:main',
            'manual = control.manual:main',
            'mini_manual = control.manual_mini:main',
            'mini_boat_mpc = control.mpc_mini:main'
        ],
    },
)
