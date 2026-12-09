import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'meu_robo_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Instala os arquivos YAML de configuração da pasta config/
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*.xml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Maria Thereza',
    maintainer_email='maitheyu@gmail.com',
    description='Pacote de controle de pose, missao e trajetoria para a Pratica 3',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pose_control_node = meu_robo_control.pose_control_node:main',
            'arvore_missao = meu_robo_control.arvore_missao:main',
            'mission_node = meu_robo_control.mission_node:main',
            'trajectory_node = meu_robo_control.trajectory_node:main',
            'gps_to_local_node = meu_robo_control.gps_to_local_node:main',
            'maneuver_pose_node = meu_robo_control.maneuver_pose_node:main',
            'rmse_node = meu_robo_control.rmse_node:main',
            'motion_noise_node = meu_robo_control.motion_noise_node:main',
            'odom_noise_node = meu_robo_control.odom_noise_node:main',
            'explorer_node = meu_robo_control.explorer_node:main',
            'definir_pose_inicial = meu_robo_control.definir_pose_inicial:main',
            'marcadores_no_mapa = meu_robo_control.marcadores_no_mapa:main',
            'converter_estacoes = meu_robo_control.converter_estacoes:main',
            'verificar_navegacao = meu_robo_control.verificar_navegacao:main',
            'enviar_meta = meu_robo_control.enviar_meta:main',
        ],
    },
)
