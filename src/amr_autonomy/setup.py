from setuptools import setup

setup(
    name='amr_autonomy', version='0.1.0', packages=['amr_autonomy'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/amr_autonomy']),
                ('share/amr_autonomy', ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True, tests_require=['pytest'],
    maintainer='MCT443s team', maintainer_email='team@example.com', license='Apache-2.0',
    description='Lane detection, ultrasonic evidence, behaviour/control and robot driver nodes.',
    entry_points={'console_scripts': [
        'base_driver = amr_autonomy.base_driver:main',
        'lane_detector = amr_autonomy.lane_detector:main',
        'obstacle_detector = amr_autonomy.obstacle_detector:main',
        'behavior = amr_autonomy.behavior_node:main',
    ]},
)
