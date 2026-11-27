from setuptools import setup

package_name = 'cg_solver'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aluno',
    maintainer_email='aluno@example.com',
    description='Navegação autônoma no labirinto do Culling Games (BFS / A*).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'part1 = cg_solver.part1_navigator:main',
            'part2 = cg_solver.part2_mapper:main',
        ],
    },
)
