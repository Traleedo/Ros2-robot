robot_desc = Command(['xacro ', xacro_file])
return LaunchDescription([
  IncludeLaunchDescription(PythonLaunchDescriptionSource(
    [get_package_share_directory('gazebo_ros'), '/launch/gazebo.launch.py']),
    launch_arguments={'world': world_file}.items()),
  Node(package='robot_state_publisher', executable='robot_state_publisher',
       parameters=[{'robot_description': robot_desc}]),
  Node(package='gazebo_ros', executable='spawn_entity.py',
       arguments=['-topic','robot_description','-entity','panda','-z','0.41']),
])
