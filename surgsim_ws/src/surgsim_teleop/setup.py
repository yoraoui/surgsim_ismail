from glob import glob

from setuptools import setup

package_name = 'surgsim_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ismail Idrissi',
    maintainer_email='student@example.com',
    description='Téléopération maître-esclave, retour haptique et métriques pédagogiques.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'teleop = surgsim_teleop.teleop_node:main',
            'virtual_master = surgsim_teleop.virtual_master:main',
            'demo_master = surgsim_teleop.demo_master:main',
            'skill_assessment = surgsim_teleop.skill_assessment:main',
        ],
    },
)
