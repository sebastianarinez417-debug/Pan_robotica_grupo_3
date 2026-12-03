from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyACM0',
        description='Puerto serial de la Pico (/dev/ttyACM0, /dev/ttyAMA0 o /tmp/ttyROS)'
    )
    camera_index_arg = DeclareLaunchArgument(
        'camera_index',
        default_value='0',
        description='Indice de la camara USB en /dev/video*'
    )
    confidence_arg = DeclareLaunchArgument(
        'confidence',
        default_value='0.45',
        description='Umbral de confianza de YOLO'
    )
    imgsz_arg = DeclareLaunchArgument(
        'imgsz',
        default_value='320',
        description='Tamano de entrada para inferencia YOLO (320 o 416)'
    )
    ticks_per_rev_arg = DeclareLaunchArgument(
        'ticks_per_rev',
        default_value='305.0',
        description='Cuentas efectivas por vuelta de rueda'
    )
    wheel_base_arg = DeclareLaunchArgument(
        'wheel_base',
        default_value='0.185',
        description='Ancho de via efectivo en metros'
    )
    turn_pwm_arg = DeclareLaunchArgument(
        'turn_pwm',
        default_value='40.0',
        description='Velocidad PWM en porcentaje para giros LEFT/RIGHT'
    )
    startup_delay_arg = DeclareLaunchArgument(
        'startup_delay_sec',
        default_value='15.0',
        description='Pausa inicial para conectar la Pico y completar el warm-up de YOLO'
    )

    serial_bridge_node = Node(
        package='robot_mision',
        executable='serial_bridge',
        name='serial_bridge',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baud': 115200,
        }],
    )

    odometry_node = Node(
        package='robot_mision',
        executable='odometry_node',
        name='odometry_node',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'wheel_radius': 0.0325,
            'wheel_base': ParameterValue(
                LaunchConfiguration('wheel_base'), value_type=float
            ),
            'ticks_per_rev': ParameterValue(
                LaunchConfiguration('ticks_per_rev'), value_type=float
            ),
            'target_distance_m': 1.00,
            'target_angle_deg': 90.0,
            'kp': 0.2,
            'base_pwm': 50.0,
            'turn_pwm': ParameterValue(
                LaunchConfiguration('turn_pwm'), value_type=float
            ),
            'maneuver_timeout_s': 8.0,
            'settle_time_s': 0.5,
        }],
    )

    yolo_camera_node = Node(
        package='robot_mision',
        executable='yolo_camera',
        name='yolo_camera',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'camera_index': ParameterValue(
                LaunchConfiguration('camera_index'), value_type=int
            ),
            'model': '~/robot_ws/yolo11n.pt',
            'confidence': ParameterValue(
                LaunchConfiguration('confidence'), value_type=float
            ),
            'imgsz': ParameterValue(
                LaunchConfiguration('imgsz'), value_type=int
            ),
            'show_window': False,
            'infer_every_seconds': 0.35,
            'always_active': False,
        }],
    )

    mission_node = Node(
        package='robot_mision',
        executable='mission_node',
        name='mission_node',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'startup_delay_sec': ParameterValue(
                LaunchConfiguration('startup_delay_sec'), value_type=float
            ),
            'scan_timeout_sec': 20.0,
            'led_hold_sec': 3.0,
            'required_consecutive_detections': 2,
            'total_cycles': 3,
        }],
    )

    return LaunchDescription([
        port_arg,
        camera_index_arg,
        confidence_arg,
        imgsz_arg,
        ticks_per_rev_arg,
        wheel_base_arg,
        turn_pwm_arg,
        startup_delay_arg,
        serial_bridge_node,
        odometry_node,
        yolo_camera_node,
        mission_node,
    ])
