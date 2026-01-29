# from setuptools import find_packages, setup

# package_name = 'normalized_POI'

# setup(
#     name=package_name,
#     version='0.0.0',
#     packages=find_packages(exclude=['test']),
#     data_files=[
#         ('share/ament_index/resource_index/packages',
#             ['resource/' + package_name]),
#         ('share/' + package_name, ['package.xml']),
#     ],
#     install_requires=['setuptools'],
#     zip_safe=True,
#     maintainer='matths',
#     maintainer_email='matteovatteroni@yahoo.it',
#     description='TODO: Package description',
#     license='TODO: License declaration',
#     tests_require=['pytest'],
#     entry_points={
#         'console_scripts': [
#         ],
#     },
# )
from setuptools import setup

package_name = 'normalized_poi'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'pyyaml', 'Pillow'],
    zip_safe=True,
    maintainer='il_tuo_nome',
    maintainer_email='tuo@email.com',
    description='Nodo ROS 2 che pubblica punti d\'interesse normalizzati convertiti in coordinate mappa reali',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'normalized_point_from_map = normalized_poi.normalized_point_from_map:main'
        ],
    },
)
