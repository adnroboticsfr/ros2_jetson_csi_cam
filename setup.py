from setuptools import setup
from glob import glob
import os

package_name = 'jetson_csi_cam'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='adnroboticsfr',
    maintainer_email='adnroboticsfr@gmail.com',
    description='CSI stereo camera driver for Jetson Orin Nano — gi.Gst, IMX219',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'stereo_node = jetson_csi_cam.stereo_node:main',
        ],
    },
)
