from setuptools import setup

package_name = 'exo_operator'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sarah Yoo',
    maintainer_email='gaeunyoo3626@gmail.com',
    description='Keyboard operator console that sends /intent to exo_controller',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': ['operator = exo_operator.operator_node:main'],
    },
)
