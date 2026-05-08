from setuptools import find_packages, setup

package_name = 'planner'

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
            'static_reference = planner.staticReference:main',
            'static_reference_path = planner.staticReferencePath:main',
            'los_planner = planner.LOS:main',
            'los_planner_4sm = planner.LOS_4stateM:main',
            'loose_baskets_path = planner.looseBasketsPath:main',
            'basket_path = planner.basketPath:main'
        ],
    },
)
