"""MoveIt 2 for the Panda without any hardware or simulator: robot_state_publisher + move_group.

The simulator (Brio, or ros2_control's mock hardware in the smoke test) provides joint_states
and the two controller actions:
  panda_arm_controller/follow_joint_trajectory  (FollowJointTrajectory)
  panda_hand_controller/gripper_cmd             (GripperCommand)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    moveit_config = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .robot_description(
            file_path="config/panda.urdf.xacro",
            mappings={"ros2_control_hardware_type": "mock_components"},
        )
        .robot_description_semantic(file_path="config/panda.srdf")
        .trajectory_execution(file_path="config/gripper_moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"])
        .to_moveit_configs()
    )

    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["0", "0", "0", "0", "0", "0", "world", "panda_link0"],
        parameters=[{"use_sim_time": use_sim_time}],
    )
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description, {"use_sim_time": use_sim_time}],
    )
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": use_sim_time,
                # A simulated arm lags its trajectory a little: be patient, not strict.
                "trajectory_execution.allowed_execution_duration_scaling": 4.0,
                "trajectory_execution.allowed_goal_duration_margin": 10.0,
                "trajectory_execution.allowed_start_tolerance": 0.05,
                "publish_robot_description": True,
                "publish_robot_description_semantic": True,
            },
        ],
    )
    # One process after another (ROS discovery is happier that way).
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            static_tf,
            TimerAction(period=1.0, actions=[robot_state_publisher]),
            TimerAction(period=2.5, actions=[move_group]),
        ]
    )
