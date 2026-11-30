from setuptools import find_packages, setup

package_name = 'rdfp_gui'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kwlee',
    maintainer_email='kwlee@todo.todo',
    description='Dataset management GUI — bag topics vs. DB tables, import, episodes, export',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dataset-gui = rdfp_gui.main:main',
            # 옛 이름 — 새 이름을 알린 뒤 같은 일을 한다 (docs/rdfpctl_사용자_가이드.md 9.2절)
            'dataset_gui = rdfp_gui.main:main_legacy_name',
        ],
    },
)
