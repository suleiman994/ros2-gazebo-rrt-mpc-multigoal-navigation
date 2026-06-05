from setuptools import find_packages, setup

package_name = 'rrt_mpc_dynamic_navigation'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='suleiman',
    maintainer_email='sulimanthyabat1994@gmail.com',
    description='RRT global planner with sampling MPC local control for dynamic obstacle navigation in Gazebo',
    license='MIT',
    entry_points={
        'console_scripts': [
            'rrt_mpc_nav = rrt_mpc_dynamic_navigation.rrt_mpc_nav_node:main',
        ],
    },
)
