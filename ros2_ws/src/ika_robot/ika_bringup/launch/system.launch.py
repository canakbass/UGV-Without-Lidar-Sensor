from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    TEKNOFEST 2026 UGV - Full Autonomy System Launch
    Launches State Machine, Vision Detectors, Controllers, Bridges, and Telemetry.
    """
    return LaunchDescription([
        # 1. State Machine (Autonomous Competition Stage Decision Engine)
        Node(
            package='ika_decision',
            executable='state_machine',
            name='state_machine',
            output='screen'
        ),
        # 2. Vision Detector (Sign Recognition & Lane Centering)
        Node(
            package='ika_vision',
            executable='detector',
            name='vision_detector',
            output='screen',
            parameters=[{'camera_source': 'ros_topic'}]
        ),
        # 3. Obstacle Detector (Slalom Cones & Dynamic Sliding Wall)
        Node(
            package='ika_vision',
            executable='obstacle_detector',
            name='obstacle_detector',
            output='screen'
        ),
        # 4. Motion Controller (PID, Steep Incline, Descents, Skid-Steer Assist)
        Node(
            package='ika_control',
            executable='controller',
            name='controller',
            output='screen'
        ),
        # Not: ika_control/navigation burada başlatılmaz; o da /cmd_vel yayınladığı için
        # controller ile çakışır ve durma etaplarında (CIKIS_DURMA vb.) aracı ilerletir.
        # 5. Serial Bridge (mock_mode=True iken Unity olmadan sahte sensör üretir)
        Node(
            package='ika_bridge',
            executable='serial_bridge',
            name='serial_bridge',
            output='screen',
            parameters=[{'mock_mode': False}]
        ),
        # 6. Web Bridge (yer tutucu düğüm)
        Node(
            package='ika_web_bridge',
            executable='web_bridge',
            name='web_bridge',
            output='screen'
        ),
        # 7. Rosbridge WebSocket (ws://localhost:9090 - Unity ve web paneli buraya bağlanır)
        Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            name='rosbridge_websocket',
            output='screen'
        ),
    ])
