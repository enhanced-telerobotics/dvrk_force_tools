from setuptools import setup


package_name = 'dvrk_force_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml', 'README.md']),
        (f'share/{package_name}/launch', ['launch/force_publisher.launch.py',
                                         'launch/force_predictor.launch.py']),
    ],
    install_requires=['setuptools', 'pyserial>=3.5'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'dvrk_force_sensor = dvrk_force_tools.sensor:main',
        'dvrk_force_manager = dvrk_force_tools.manager:main',
        'dvrk_force_predictor = dvrk_force_tools.predict:main',
    ]},
)
