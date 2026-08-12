import os

from setuptools import find_packages, setup

package_name = 'ditto_ui'

# web/(정적 프론트)는 일부러 share에 설치하지 않는다.
# HTML/CSS/JS를 한 줄 고칠 때마다 colcon build를 강요하지 않기 위해서다.
# paths.WEB_DIR이 워크스페이스 소스 트리(src/ditto_ui/web)를 직접 가리키고,
# server.py가 그 경로를 StaticFiles로 마운트한다.
# (ditto_system/setup.py가 skills/를 share에 넣지 않은 것과 같은 판단)

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey4090',
    maintainer_email='rokey4090@todo.todo',
    description=(
        'Ditto Pendant UI - ditto_system 파이프라인(시연 녹화 -> 스킬 생성 -> 실행)을 '
        '두산 티칭펜던트 스타일 웹 UI로 조작한다. FastAPI(:8010) + 정적 프론트.'
    ),
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ui_server = ditto_ui.server:main',
        ],
    },
)
