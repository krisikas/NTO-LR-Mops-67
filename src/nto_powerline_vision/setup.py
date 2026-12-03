from setuptools import find_packages, setup

package_name = 'nto_powerline_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='krisik',
    maintainer_email='kristur79@gmail.com',
    description='Multi-tower power line computer vision inspection node for NTO.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tower_inspector_node = nto_powerline_vision.tower_inspector_node:main'
        ],
    },
)
