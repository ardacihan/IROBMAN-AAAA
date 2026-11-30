from setuptools import setup

package_name='student_manipulation_msgs'

setup(
    name=package_name,
    version='0.0.1',
    packages=['student_manipulation_msgs'],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user@todo.todo',
    maintainer_email='user@todo.todo',
    description='Custom planning services for the student manipulation pipeline.',
    license='Apache-2.0',
)
