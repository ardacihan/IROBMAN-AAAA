from glob import glob

from setuptools import setup

package_name = 'student_manipulation'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            'share/' + package_name + '/launch',
            glob('launch/*.launch.py')
        ),
    ],

    install_requires=['setuptools'],

    zip_safe=True,

    entry_points={
        'console_scripts': [
            'perception = student_manipulation.perception:main',
            'perception_nn = student_manipulation.perception_nn:main',
            'planning = student_manipulation.planning:main',
            'task = student_manipulation.task:main',
            'ground_truth = student_manipulation.ground_truth:main',
            'main = student_manipulation.main:main',
            'execution = student_manipulation.execution_service:main',
            'scene_manager = student_manipulation.scene:main',
            'viz = student_manipulation.viz:main',
        ],
    },
)