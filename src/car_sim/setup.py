from glob import glob
from setuptools import setup

setup(
    name='car_sim',
    version='0.0.1',
    packages=['car_sim'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/car_sim']),
        ('share/car_sim', ['package.xml']),
        ('share/car_sim/worlds', glob('worlds/*.sdf')),
        ('share/car_sim/models/car', glob('models/car/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Project maintainer',
    maintainer_email='maintainer@example.com',
    description='Incremental vehicle simulation learning project',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'bev = car_sim.bev:main',
        'steering = car_sim.steering:main',
    ]},
)
