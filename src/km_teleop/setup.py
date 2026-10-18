from setuptools import find_packages, setup

package_name = 'km_teleop'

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
    description='Kara Muhafiz Qt surus paneli: klavye ile manuel surus, e-stop, mod ve durum gostergesi',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'drive_panel = km_teleop.drive_panel:main',
        ],
    },
)
