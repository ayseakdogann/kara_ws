from setuptools import find_packages, setup

package_name = 'km_autonomy'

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
    maintainer='Ayşe Akdoğan',
    maintainer_email='akdogan2004@gmail.com',
    description='Kara Muhafiz otonomi: waypoint rotasi, pure pursuit, gorev durum makinesi',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'path_follower = km_autonomy.path_follower_node:main',
        ],
    },
)
