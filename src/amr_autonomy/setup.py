from setuptools import setup

setup(
    name='amr_autonomy', version='0.1.0', packages=['amr_autonomy', 'amr_autonomy.hardware'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/amr_autonomy']),
                ('share/amr_autonomy', ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True, tests_require=['pytest'],
    maintainer='MCT443s team', maintainer_email='team@example.com', license='MIT',
    description='Lane detection, ultrasonic evidence, behaviour/control, robot driver and hardware camera/calibration nodes.',
    entry_points={'console_scripts': [
        'base_driver = amr_autonomy.base_driver:main',
        'lane_detector = amr_autonomy.lane_detector:main',
        'obstacle_detector = amr_autonomy.obstacle_detector:main',
        'behavior = amr_autonomy.behavior_node:main',
        'camera_node = amr_autonomy.hardware.camera_node:main',
        'intrinsic_calibrator_node = amr_autonomy.hardware.intrinsic_calibrator_node:main',
        'lane_calibrator_node = amr_autonomy.hardware.lane_calibrator_node:main',
        'lane_centering_node = amr_autonomy.hardware.lane_centering_node:main',
        'esp32_bridge_node = amr_autonomy.hardware.esp32_bridge_node:main',
        'generate_checkerboard = amr_autonomy.hardware.calibration_io:generate_checkerboard_cli',
    ]},
)
