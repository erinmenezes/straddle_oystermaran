from setuptools import find_packages, setup

package_name = 'visualizations'

# print(find_packages(exclude=['test']))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml'],),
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
            'plot_pose = visualizations.plotPose:main',
            'plot_loose_pose = visualizations.plotLoosePose:main',
            'visualizer = visualizations.plotter:main',
            'no_plot_pose = visualizations.plotPose_noPlots:main',
        ],
    },
)
