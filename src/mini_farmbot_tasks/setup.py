from setuptools import find_packages, setup

package_name = 'mini_farmbot_tasks'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/task_server.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rafaelrohrer',
    maintainer_email='rohreraf@students.zhaw.ch',
    description='Task server of the Mini Farmbot: enable/stop services and move_to action.',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'task_server = mini_farmbot_tasks.task_server:main',
        ],
    },
)
