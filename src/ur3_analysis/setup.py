from setuptools import find_packages, setup

package_name = 'ur3_analysis'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/notebooks', ['notebooks/analysis.ipynb']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Francisco Campayo Jiménez',
    maintainer_email='fran@todo.todo',
    description='Métricas de experimentos del UR3 a partir de rosbag2 (Fase 3A.3)',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'analyze = ur3_analysis.analyze:main',
        ],
    },
)
