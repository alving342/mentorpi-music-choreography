from setuptools import find_packages, setup

package_name = 'mentorpi_dance'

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
    description='Makes the MentorPi (Ackermann) dance to a song\'s beats',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dance_node = mentorpi_dance.dance_node:main',
            'beat_listener = mentorpi_dance.beat_listener:main',
            'live_dance_node = mentorpi_dance.live_dance_node:main',
        ],
    },
)
