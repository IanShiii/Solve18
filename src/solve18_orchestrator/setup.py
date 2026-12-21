from setuptools import find_packages, setup

package_name = 'solve18_orchestrator'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ian',
    maintainer_email='ianshi1026@gmail.com',
    description='Solve18 scan and execution orchestrator.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'solve18_orchestrator = solve18_orchestrator.solve18_orchestrator:main',
        ],
    },
)
