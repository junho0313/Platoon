import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # config 파일 경로 취득
    config_path = os.path.join(
        get_package_share_directory('platoon'), 'config', 'control_params.yaml'
    )

    control_node = Node(
        package='platoon',
        executable='control_node',
        name='control_node',
        output='screen',
        parameters=[config_path],  # YAML 파일 경로 전달
    )

    # 1. 카메라 인지 노드
    lane_detector = Node(
        package='platoon',
        executable='lane_detector_node',
        name='lane_detector_node',
        output='screen'
    )

    # 2. 플래툰 할때는 이 코드로
    '''
    fsm_decision = Node(
        package='platoon',
        executable='fsm_decision_node',
        name='fsm_decision_node',
        output='screen',
        parameters=[{
            'vehicle_id': 1,
            'is_designated_leader': False,
        }]
    )
    '''

    # 2-1. 단독 주행 판단 노드
    decision = Node(
        package='platoon',
        executable='decision_node',
        name='decision_node',
        output='screen',
        parameters=[{
            'cruise_speed': 2,
            'branch_speed': 1,
            'lost_stop': True,
            'offset_gain': 0.15,
            'target_recovery_deg': 25.0,
        }]
    )

    # 3. STM32 제어 / UART 통신 노드
    control = Node(
        package='platoon',
        executable='control_node',
        name='control_node',
        output='screen',
        parameters=[{
            'port': '/dev/ttyACM0',  # <--- /dev/ttyUSB0 에서 /dev/ttyACM0 로 변경!
            'baud': 115200,
        }]
    )
    
    # control 노드를 배열에 추가했습니다.
    return LaunchDescription([
        lane_detector,
        decision,
        control
    ])