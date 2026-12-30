from setuptools import find_packages, setup

package_name = 'elevator_control'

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
    maintainer='Ángela Sal González',
    maintainer_email='asalgon@upv.edu.es',
    description='Control, monitorizacion y cliente de accion de un ascensor simulado en ROS2',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    # Registro de ejecutables del paquete (nombre_ejecutable = paquete.modulo:funcion)
    # Referencia: Practica8.pdf pag. 4, UT7.pdf diap. 37 y UT9_codigo/my_robot_actions/setup.py
    entry_points={
        'console_scripts': [
            'run_elevator = elevator_control.elevator_node:main',
            'run_monitor = elevator_control.monitor_node:main',
            'call_elevator = elevator_control.call_elevator:main',
        ],
    },
)
