from setuptools import setup

package_name = 'ibvs_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/ibvs_controller.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Matteo Vatteroni',
    maintainer_email='user@example.com',
    description='IBVS controller node for monocular camera and mobile base',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ibvs_controller_node = ibvs_controller.ibvs_controller_node:main',
            'ibvs_controller_Yolostereo = ibvs_controller.ibvs_controller_node_YOLOstereo:main',
            'pbvs_controller_Yolostereo = ibvs_controller.pbvs_controller_node_YOLOstereo:main',
        ],
    },
)


