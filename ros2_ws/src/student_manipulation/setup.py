from setuptools import setup

setup(
    name='student_manipulation', version='0.0.1', packages=['student_manipulation'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/student_manipulation']),
                ('share/student_manipulation', ['package.xml']),
                ('share/student_manipulation/launch', ['launch/lab.launch.py']),
                ('share/student_manipulation/urdf',
                 ['urdf/franka_sim.urdf.xacro', 'urdf/camera_gripper.xacro'])],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'main = student_manipulation.main:main',
        'task = student_manipulation.task:main',
        'stack = student_manipulation.stack:main',
        'ground_truth = student_manipulation.ground_truth:main',
        'spawn_scene = student_manipulation.spawn_scene:main',
    ]},
)
