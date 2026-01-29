from setuptools import find_packages, setup

package_name = 'utility_data'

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
    maintainer='matths',
    maintainer_email='matteovatteroni@yahoo.it',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': ['path_recorder = utility_data.path_save:main',
                            'plot_gradient_planner = utility_data.Plot_planner:main',
        ],
    },
)
