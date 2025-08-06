from setuptools import find_packages, setup

package_name = 'nav1_bridge_nav2'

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
    maintainer='tai',
    maintainer_email='nexoncolors@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'nav1_nav2_bridge = nav1_bridge_nav2.nav1_nav2_bridge:main',
        ],
    },
)
