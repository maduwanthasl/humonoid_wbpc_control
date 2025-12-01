from setuptools import find_packages, setup

package_name = 'h1_wbpc'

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
    maintainer='shevi',
    maintainer_email='hirushamaduwantha0@gmail.com',
    description='Whole-body posture controller (lite) for Unitree H1',
    license='Apache License 2.0',
    tests_require=['pytest'],
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'wbpc_right_arm_ik = h1_wbpc.wbpc_right_arm_ik:main',
        ],
    },
)
