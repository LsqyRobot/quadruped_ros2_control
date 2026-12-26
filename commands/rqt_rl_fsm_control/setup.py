from setuptools import setup

package_name = 'rqt_rl_fsm_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'plugin.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LsqyRobot',
    maintainer_email='lsqy_robot@example.com',
    description='rqt page for manual Go2 RL FSM control (damping / stand_up / RL)',
    license='Apache-2.0',
    tests_require=['pytest'],
)
