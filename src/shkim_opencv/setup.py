from setuptools import find_packages, setup

package_name = 'shkim_opencv'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/sobel_edge.launch.py',
            'launch/multi_edge.launch.py',
        ]),
        ('share/' + package_name + '/config', ['config/sobel_edge.rviz']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='exit',
    maintainer_email='exit@todo.todo',
    description='ROS2 Sobel edge detection with USB camera',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'sobel_edge_node = shkim_opencv.sobel_edge_node:main',
            'multi_edge_publisher = shkim_opencv.multi_edge_publisher:main',
            'edge_viewer = shkim_opencv.edge_viewer:main',
            'multi_edge_node = shkim_opencv.multi_edge_node:main',
        ],
    },
)
