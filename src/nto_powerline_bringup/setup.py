from setuptools import find_packages, setup

package_name = 'nto_powerline_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/mission.launch.py']),
        ('share/' + package_name + '/config', ['config/mission_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='krisik',
    maintainer_email='kristur79@gmail.com',
    description='Unified bringup launch package for NTO power line inspection.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
