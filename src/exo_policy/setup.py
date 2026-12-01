from setuptools import setup

package_name = 'exo_policy'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Sarah Yoo',
    maintainer_email='gaeunyoo3626@gmail.com',
    description='Runs an exported exo-RL-mujoco policy and publishes /policy_torque',
    license='Apache-2.0',
    entry_points={'console_scripts': ['policy = exo_policy.policy_node:main']},
)
