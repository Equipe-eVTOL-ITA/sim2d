import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'sim2d'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Os mapas sao instalados para que o launch os encontre pelo
        # ament_index, e nao por caminho relativo ao diretorio de onde alguem
        # por acaso rodou o comando.
        (os.path.join('share', package_name, 'maps'), glob('maps/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'lotes'), glob('lotes/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Equipe eVTOL ITA',
    maintainer_email='angelo.marconi.pavan@gmail.com',
    description='Simulador 2D que se faz passar pelo PX4, para testar missoes sem Gazebo',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'sim2d = sim2d.no:main',
            'lote = sim2d.lote:main',
            'missao_reta = sim2d.missao_reta:main',
            'gerar_sdf = sim2d.sdf:main',
        ],
    },
)
