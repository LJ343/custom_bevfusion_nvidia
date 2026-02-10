#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
from launch.actions import SetEnvironmentVariable
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
	
    pkg_share_path = get_package_share_directory('bevfusion')
    node = Node(
	package="bevfusion",  
	executable="bevfusion_node",  
	name='bevfusion_node',       
	output='screen', 
        # prefix=['xterm -e gdb -ex run --args'],
        emulate_tty=True,
	# 参数列表
	parameters=[
	    {'model_name': 'resnet50int8'},
		{'precision' : 'int8'}
	]
    )
	
    return LaunchDescription([SetEnvironmentVariable(name='LD_LIBRARY_PATH',
    			      value= pkg_share_path+'/lib:' + os.environ.get('LD_LIBRARY_PATH','')),
    			      node])
