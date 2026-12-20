from setuptools import setup

setup(
    name='amr_sim', version='0.1.0', packages=['amr_sim'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/amr_sim']),
                ('share/amr_sim', ['package.xml']),
                ('share/amr_sim/config', ['config/bridge.yaml'])],
    install_requires=['setuptools'], zip_safe=True, tests_require=['pytest'],
    maintainer='MCT443s team', maintainer_email='team@example.com', license='Apache-2.0',
    description='Gazebo worlds, sim-only ultrasonic model, evaluator and plots (simulator truth lives here).',
    entry_points={'console_scripts': [
        'ultrasonic_sim = amr_sim.ultrasonic_sim:main',
        'evaluator = amr_sim.evaluator:main',
        'world_gen = amr_sim.world_gen:main',
        'plot_runs = amr_sim.plot_runs:main',
    ]},
)
