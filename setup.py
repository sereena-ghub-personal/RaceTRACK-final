from setuptools import find_packages, setup

package_name = 'final_project'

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
    maintainer='sereena',
    maintainer_email='sereena2342@gmail.com',
    description='Final robotics project package',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_publisher = final_project.camera_publisher:main',
            'camera_record = final_project.camera_record:main',
            'trackcontroller_sub = final_project.trackcontroller_sub:main',
        ],
    },
)
