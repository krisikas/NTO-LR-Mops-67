from setuptools import find_packages, setup

package_name = 'nto_powerline_web'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/web', [
            'web/index.html',
            'web/style.css',
            'web/app.js',
            'web/baroque-fresco.webp',
            'web/royal-damask.webp',
            'web/gilded-frame.webp',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='krisik',
    maintainer_email='kristur79@gmail.com',
    description='Baroque web dashboard and ROS 2 HTTP/SSE bridge for NTO power line inspection.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'web_server_node = nto_powerline_web.web_server_node:main'
        ],
    },
)
