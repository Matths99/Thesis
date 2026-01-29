from setuptools import setup
package_name = 'coverage_path_controller'
setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/path_follower.launch.py']),
        ('share/' + package_name, ['README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='you@example.com',
    description='Path-following controller with heading tracking.',
    license='BSD-3-Clause',
    entry_points={'console_scripts': ['path_follower_pursuit = coverage_path_controller.path_follower_node_pursuit:main',
                                      'path_follower_stanley = coverage_path_controller.path_follower_node_stanley:main',
                                      'path_follower_SE2 = coverage_path_controller.path_follower_node_SE2:main',
                                      'one_shot_publisher = coverage_path_controller.path_single_publisher:main']},
)
