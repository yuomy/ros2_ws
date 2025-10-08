from setuptools import find_packages, setup

package_name = 'heart_controller'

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
    maintainer='line',
    maintainer_email='2837795781b@gmail.com',
    description='national holiday work is not a good shit',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pid_heart_drawer = heart_controller.pid_heart_drawer:main',
        ],
    },
)