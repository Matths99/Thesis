import launch
from launch.actions import (
    ExecuteProcess,
    DeclareLaunchArgument,
    RegisterEventHandler,
    SetEnvironmentVariable,
    IncludeLaunchDescription,
    TimerAction
)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution
)
from launch.actions import ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os 


def generate_launch_description():
    ld = launch.LaunchDescription()

    # Launch configurations
    gz_verbosity = LaunchConfiguration("gz_verbosity")
    robot_xacro = LaunchConfiguration("robot_xacro")
    world_name = LaunchConfiguration("world_name")
    xacro_pkg = LaunchConfiguration("xacro_pkg")
    control_cfg_file_name = LaunchConfiguration("control_cfg_file_name")
    log_level = LaunchConfiguration("log_level")
    use_lidar_3D = LaunchConfiguration("use_lidar_3D")    #riattivare per poter usare lidar
    use_camera = LaunchConfiguration("use_camera")
    control_cfg_pkg = LaunchConfiguration("control_config_pkg")
    joystic_teleop = LaunchConfiguration("joystic_teleop")
    robot_namespace = LaunchConfiguration("robot_namespace")
    pub_tf_gt = LaunchConfiguration("pub_tf_gt")
    map_yaml = LaunchConfiguration("map_yaml")

    # heightmap_bag_path = LaunchConfiguration("heightmap_bag_path") #deccomentare per mappe di livello 


    # Declare arguments
    ld.add_action(DeclareLaunchArgument("gz_verbosity", default_value="3"))
    ld.add_action(DeclareLaunchArgument("robot_xacro", default_value="omnicar.xacro"))
    ld.add_action(DeclareLaunchArgument("world_name", default_value="empty.sdf"))
    ld.add_action(DeclareLaunchArgument("xacro_pkg", default_value="mulinex_description"))
    ld.add_action(DeclareLaunchArgument("control_config_pkg", default_value="mulinex_ignition"))
    ld.add_action(DeclareLaunchArgument("control_cfg_file_name", default_value="omnicar.yaml"))
    ld.add_action(DeclareLaunchArgument("log_level", default_value="warn"))
    ld.add_action(DeclareLaunchArgument("use_lidar_3D", default_value="true"))             #riattivare per poter usare lidar 
    ld.add_action(DeclareLaunchArgument("joystic_teleop", default_value="true"))
    ld.add_action(DeclareLaunchArgument("robot_namespace", default_value="omnicar/"))
    ld.add_action(DeclareLaunchArgument("pub_tf_gt", default_value="false"))
    ld.add_action(DeclareLaunchArgument("map_yaml", default_value="mappa.yaml"))
    ld.add_action(DeclareLaunchArgument("use_camera", default_value="true"))
    ld.add_action(DeclareLaunchArgument("heightmap_bag_path", default_value="/home/matths/Desktop/PROGETTOFINALE/WSAMCLTEST/src/mulinex_maps/maps/heightmap_bag2"))  #change with your path
    ld.add_action(DeclareLaunchArgument("headless", default_value="false"))




    # Paths
    package_share_path = FindPackageShare('mulinex_ignition')
    xacro_file_path = PathJoinSubstitution([
        FindPackageShare(xacro_pkg), 'urdf', robot_xacro
    ])
    conf_file_path = PathJoinSubstitution([
        package_share_path, 'config', control_cfg_file_name
    ])
    models_path = PathJoinSubstitution([
        package_share_path, 'models'
    ])
    world_path = PathJoinSubstitution([
        package_share_path, 'world', world_name
    ])
    rviz_config_file = PathJoinSubstitution([
        FindPackageShare("mulinex_ignition"), "rviz", "sim_config.rviz"
    ])

    # Environment variables
    gz_env = {
        'GZ_SIM_SYSTEM_PLUGIN_PATH': ':'.join([
            os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
            os.environ.get('LD_LIBRARY_PATH', '')
        ]),
        'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': ':'.join([
            os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', ''),
            os.environ.get('LD_LIBRARY_PATH', '')
        ])
    }

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'
            ])
        ]),
        launch_arguments={
            'gz_args': [world_path, ' -v 4', ' -r']# 'gz_args': [world_path, ' -v ', ' -r']   #'gz_args': [world_path, ' -v 4', ' -r']
        }.items()
    )

    # Decommentare per mappe di livello
    # heightmap_bag_player = ExecuteProcess(
    #     cmd=[
    #         'ros2', 'bag', 'play',
    #         heightmap_bag_path,
    #         '--loop'
    #         # Non usare --clock perché hai già /clock da Gazebo
    #     ],
    #     output='screen'
    # )
    
    # ld.add_action(heightmap_bag_player)

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            [robot_namespace, "imu@sensor_msgs/msg/Imu@ignition.msgs.IMU"],
            [robot_namespace, "gt_odom@nav_msgs/msg/Odometry@ignition.msgs.Odometry"],
            "/clock@rosgraph_msgs/msg/Clock@ignition.msgs.Clock",
            [robot_namespace, "rgl_lidar@sensor_msgs/msg/PointCloud2@ignition.msgs.PointCloudPacked"],            #momentanemente disattivato riattivare per poter usare lidar
            [robot_namespace, "rgl_lidar/scan@sensor_msgs/msg/LaserScan@ignition.msgs.LaserScan"],        #momentanemente disattivato riattivare per poter usare lidar                            
            [robot_namespace, "camera_left_image@sensor_msgs/msg/Image@ignition.msgs.Image"],
            [robot_namespace, "camera_left_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo"],
            [robot_namespace, "camera_right_image@sensor_msgs/msg/Image@ignition.msgs.Image"],
            [robot_namespace, "camera_right_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo"],
            # [robot_namespace, "camera_left/image@sensor_msgs/msg/Image@ignition.msgs.Image"],
            # [robot_namespace, "camera_left/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo"],
            # [robot_namespace, "camera_right/image@sensor_msgs/msg/Image@ignition.msgs.Image"],
            # [robot_namespace, "camera_right/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo"],
        ],
        output="screen"
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": Command([
                "xacro ", xacro_file_path,
                " use_gazebo:=true yaml_file:=", conf_file_path,
                " lidar_3D:=", use_lidar_3D,      
                " robot_namespace:=", robot_namespace,
            ]),
            "frame_prefix": robot_namespace,
            "use_sim_time": True
        }]
    )


    gazebo_gt = Node(
        package="mulinex_ignition",
        executable="gt_odom_pub",
        name="gt_odom_pub",
        parameters=[{"robot_name": "omnicar/", "use_sim_time": True}],
        output="screen",
        condition=IfCondition(pub_tf_gt)
    )

    map_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_gtodom',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'omnicar/gt_odom']
    )

    odom_baselink_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='gtodom_to_base_link',
        arguments=['0', '0', '0', '0', '0', '0', 'omnicar/gt_odom', 'omnicar/base_link']
    )

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name", "mulinex",
            "-topic", "robot_description",
            # "-z", "1.0", "-x", "-12",
            # "-z", "1.0", "-x", "-2","-y", "1",
            #SNAKE 
            # "-z", "1.0", "-x", "-8.975","-y", "13.55",
            #VORNOI
            "-z", "1.0", "-y", "0",
            #WAREHOUSE
            # "-z", "1.0", "-x", "-0.83","-y","-19.25", "-Y", "-3.14",
            "--ros-args", "--log-level", log_level
        ],
        parameters=[{"use_sim_time": True}]
    )

    omni_control_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['omni_control', '--param-file', conf_file_path]
    )

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--param-file', conf_file_path]
    )

    map_server_node = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        parameters=[{
            "yaml_filename": PathJoinSubstitution([
                FindPackageShare("mulinex_maps"), "maps", map_yaml
            ]),
            "use_sim_time": True
        }],
        output="screen"
    )

    lifecycle_manager_node = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_map",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "autostart": True,
            "node_names": ["map_server"]
        }]
    )

    tf_map_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_to_odom",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        parameters=[{"use_sim_time": True}],
        output="screen"
    )

    joy_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('omni_mulinex_joystic'),
                'launch', 'start_joy_sim.launch.py'
            ])
        ]),
        condition=IfCondition(joystic_teleop)
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config_file],
        parameters=[{"use_sim_time": True}],
        output="screen"
    )

    rviz_timer = TimerAction(
        period=3.0,
        actions=[rviz_node]
    )

    activate_map_server = TimerAction(
        period=2.0,
        actions=[
            ExecuteProcess(
                cmd=['ros2', 'lifecycle', 'set', '/map_server', 'deactivate'],
                output='screen'
            )
        ]
    )

    # mission_manager_node = Node(
    #     package="manager",
    #     executable="mission_manager",
    #     name="mission_manager",
    #     parameters=[{
    #         "use_sim_time": True
    #     }],
    #     output="screen"
    # )

    # path_follower_node = Node(
    #     package="coverage_path_controller",
    #     executable="path_follower_stanley",
    #     name="path_follower",
    #     parameters=[{
    #         "use_sim_time": True,
    #         "path_topic": "/mission_path",
    #         "odom_topic": "/omnicar/gt_odom",
    #         "cmd_vel_topic": "/controlled_vel"
    #     }],
    #     output="screen"
    # )

    # stereo_yolo_node_investigation = Node(
    #     package="yolo_localizer",
    #     executable="yolo_for_IBVS",
    #     name="stereo_yolo",
    #     parameters=[{
    #         "use_sim_time": True
    #     }],
    #     output="screen"
    # )

    # pbvs_node = Node(
    #     package="ibvs_controller",
    #     executable="pbvs_controller_Yolostereo",
    #     name="pbvs_controller",
    #     parameters=[{
    #         "use_sim_time": True
    #     }],
    #     output="screen"
    # )

    # gradient_planner_node = Node(
    #     package="confidence_gradient_planner",
    #     executable="gradient_pbvs_planner",
    #     name="gradient_planner",
    #     parameters=[{
    #         "use_sim_time": True,
    #         "heatmap_path": "/path/to/H.npy"
    #     }],
    #     output="screen"
    # )



   # 1. Setup ambientale
    ld.add_action(SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", models_path))
    ld.add_action(SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", models_path))
    ld.add_action(SetEnvironmentVariable("IGN_GAZEBO_MODEL_PATH", models_path))

    # 2. Avvio Ignition
    ld.add_action(sim)

    # 3. Robot description e spawning
    ld.add_action(robot_state_publisher_node)
    ld.add_action(spawn_entity)

    # 4. Joint state + spawner al termine del spawn
    ld.add_action(joint_state_broadcaster)
    ld.add_action(RegisterEventHandler(
        OnProcessExit(target_action=spawn_entity, on_exit=[omni_control_spawner])
    ))

    # 5. TF e ground truth
    ld.add_action(gazebo_gt)
    ld.add_action(map_odom_tf)
    ld.add_action(odom_baselink_tf)
    ld.add_action(tf_map_odom)

    # 6. Nav2 map server e lifecycle
    ld.add_action(map_server_node)
    ld.add_action(lifecycle_manager_node)
    ld.add_action(activate_map_server)

    # 7. Bridge Ignition <-> ROS
    ld.add_action(bridge)

    # 8. Input e visualizzazione
    ld.add_action(joy_launch)
    ld.add_action(rviz_timer)

    # # 9. Mission manager
    # ld.add_action(mission_manager_node)

    # # 10. Path follower Stanley
    # ld.add_action(path_follower_node)
    
    # # 11. Stereo YOLO triangulation (investigation)
    # ld.add_action(stereo_yolo_node_investigation)

    # # 12. Gradient planner
    # ld.add_action(gradient_planner_node)

    # # 13. PBVS controller
    # ld.add_action(pbvs_node)
    return ld



