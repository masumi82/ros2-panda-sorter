from setuptools import setup

package_name = 'panda_sorter'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='m-horiuchi',
    maintainer_email='mylifestyle.mh9482@gmail.com',
    description='Panda arm cube sorter with MoveIt 2 for pick-and-sort operations',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'sorter_node = panda_sorter.sorter_node:main',
    ]},
)
