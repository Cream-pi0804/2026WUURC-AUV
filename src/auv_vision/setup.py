from setuptools import find_packages, setup

package_name = 'auv_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/vision.launch.py']),
        ('share/' + package_name + '/config', ['config/vision.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ni',
    maintainer_email='3310056144@qq.com',
    description='OpenCV AUV marker and line detector',
    license='MIT',
    entry_points={'console_scripts': ['vision_node = auv_vision.vision_node:main']},
)
