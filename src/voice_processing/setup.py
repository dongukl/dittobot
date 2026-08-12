from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'voice_processing'

# glob('resource/*')는 점(.)으로 시작하는 파일을 못 잡으므로 .env를 따로 넣는다.
# 단 .env는 비밀값이라 저장소에 없다(.env.example을 복사해서 만든다). 없을 때도
# 목록에 넣어두면 "can't copy 'resource/.env'"로 빌드가 실패해, 키를 아직 안 넣은
# 사람은 빌드조차 못 한다. 그래서 있을 때만 추가한다.
RESOURCE_FILES = glob('resource/*')
if os.path.exists('resource/.env'):
    RESOURCE_FILES.append('resource/.env')

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        (os.path.join('share', package_name, 'resource'), RESOURCE_FILES),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey',
    maintainer_email='rokey@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'get_keyword = voice_processing.get_keyword:main',
        ],
    },
)
