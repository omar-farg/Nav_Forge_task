from setuptools import find_packages, setup

package_name = 'bt_task'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'mission.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='omar',
    maintainer_email='omar@todo.todo',
    description='Behavior Tree mission package',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'run_mission = bt_task.run_mission:main',
        ],
    },
)
