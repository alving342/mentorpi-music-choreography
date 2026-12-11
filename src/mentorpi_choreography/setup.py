from setuptools import find_packages, setup

package_name = 'mentorpi_choreography'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jorge Burgos',
    maintainer_email='jorgeburgos859@gmail.com',
    description='Music choreography for the MentorPi A1 (adapted from '
                'music-aware-robot-choreography-ros2)',
    license='Academic and educational use',
    entry_points={
        'console_scripts': [
            'choreography = mentorpi_choreography.choreography_node:main',
        ],
    },
)
