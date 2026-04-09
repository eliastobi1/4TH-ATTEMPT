from setuptools import find_packages, setup

package_name = 'wall_follower'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='eliastobi1',
    maintainer_email='emessifat@eada.net',
    description='Creed — left-wall-following maze navigator for robomaze',
    license='MIT',
    entry_points={
        'console_scripts': [
            'wall_follower_node = wall_follower.wall_follower_node:main',
        ],
    },
)
