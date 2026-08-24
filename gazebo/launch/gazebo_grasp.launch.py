"""Task 8(挑戦枠): Gazebo Classic上でPandaを起動し、キューブ把持を試す環境。

ステージ1(panda_sorter/, scripts/run_sorter.sh, config/scene.yaml)は一切変更しない。
このlaunchはgazebo/ディレクトリ配下の新規ファイルのみで完結する。

GUI(gzclient)は起動しない(headless)。検証は数値(トピック購読)で行うため、
WSLgの描画負荷やGUI起動失敗のリスクを避ける狙い。
"""
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

GAZEBO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def generate_launch_description():
    world_file = os.path.join(GAZEBO_DIR, 'worlds', 'grasp_test.world')
    xacro_file = os.path.join(GAZEBO_DIR, 'urdf', 'panda_gazebo.urdf.xacro')
    controllers_yaml = os.path.join(GAZEBO_DIR, 'config', 'panda_controllers.yaml')

    urdf_compact = os.path.join(GAZEBO_DIR, 'scripts', 'urdf_compact.py')
    # gazebo_ros2_controlプラグインが robot_description を
    # `--param robot_description:=<xml>` というROSパラメータ上書きルール文字列に
    # 変換して再パースするため、改行入りXMLだとrclの引数パーサが壊れる
    # (docs/gazebo_challenge.md参照)。1行に圧縮したURDFを渡す。
    robot_description = ParameterValue(Command([
        'bash -c "xacro ', xacro_file, ' controllers_yaml:=', controllers_yaml,
        ' | python3 ', urdf_compact, '"'
    ]), value_type=str)

    # meshesはpackage://xxx/... -> Gazebo内部でmodel://xxx/...に変換される。
    # GAZEBO_MODEL_PATHに/opt/ros/humble/shareを入れておくと
    # model://moveit_resources_panda_description/... が
    # /opt/ros/humble/share/moveit_resources_panda_description/... に解決される。
    ros_share_dir = '/opt/ros/humble/share'
    gzserver = ExecuteProcess(
        cmd=[
            'gzserver', '--verbose',
            '-s', 'libgazebo_ros_init.so',
            '-s', 'libgazebo_ros_factory.so',
            world_file,
        ],
        output='screen',
        additional_env={
            'GAZEBO_MODEL_PATH': ros_share_dir + os.pathsep + os.environ.get('GAZEBO_MODEL_PATH', ''),
        },
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'panda',
            '-x', '0.0', '-y', '0.0', '-z', '0.4',
            '-timeout', '90.0',
        ],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller'],
        output='screen',
    )

    gripper_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller'],
        output='screen',
    )

    return LaunchDescription([
        gzserver,
        robot_state_publisher,
        spawn_entity,
        joint_state_broadcaster_spawner,
        arm_controller_spawner,
        gripper_controller_spawner,
    ])
