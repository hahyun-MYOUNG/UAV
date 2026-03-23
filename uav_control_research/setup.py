from setuptools import find_packages, setup

package_name = 'uav_control_research'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', [
            'launch/apf_only.launch.py',
            'launch/mpc_only.launch.py',
            'launch/hybrid.launch.py',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Codex',
    maintainer_email='research@example.com',
    description='Research-oriented APF, MPC and hybrid switching controllers for PX4 Gazebo UAV experiments.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'apf_controller_node = uav_control_research.apf_controller_node:main',
            'mpc_controller_node = uav_control_research.mpc_controller_node:main',
            'hybrid_supervisor_node = uav_control_research.hybrid_supervisor_node:main',
        ],
    },
)
