import os
import socket

import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _running_sim_pids():
    """PIDs of any live sim_node processes (excluding this launch process)."""
    pids = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit() or int(entry) == os.getpid():
            continue
        try:
            with open(f'/proc/{entry}/cmdline', 'rb') as f:
                cmdline = f.read().decode('utf-8', 'replace')
        except OSError:
            continue  # process exited, or not ours to read
        if 'extend_sim/sim_node' in cmdline:
            pids.append(entry)
    return pids


def _check_no_orphan_sim(context, *args, **kwargs):
    """Fail the launch early if a sim_node is already running.

    Docker host networking puts every sim_node on one ROS graph, so a second one
    competes on /joint_states with its own physics. sim_node itself refuses to
    start in that case, but without this check the launch would still bring up
    the viewer and recorder and wire them to the *stale* sim — which looks like
    a working system that ignores your commands. Probing the same abstract unix
    socket the node guards with detects exactly the condition it would reject.
    """
    probe = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        probe.bind('\0extend_sim_node')
    except OSError:
        pids = _running_sim_pids()
        hint = (f'kill -9 {" ".join(pids)}' if pids else
                "ps -eo pid,cmd | grep extend_sim/sim_node")
        raise RuntimeError(
            'An extend_sim_node is already running on this ROS graph — refusing '
            'to launch a second one. Stop it (Ctrl-C in its terminal), or clear '
            f'the stale orphan:\n    {hint}'
        )
    finally:
        # Release immediately: the node we are about to spawn must be able to
        # take the lock itself. This is a probe, not the lock holder.
        probe.close()
    return []


def generate_launch_description():
    scene_arg = DeclareLaunchArgument(
        'scene',
        default_value='gripper',
        description='Scene to load: gripper or xhand'
    )

    scene = LaunchConfiguration('scene')
    use_viewer = LaunchConfiguration('use_viewer')

    sim_node = Node(
        package='extend_sim',
        executable='sim_node',
        name='extend_sim_node',
        # value_type is required: a LaunchConfiguration substitutes as a STRING,
        # which would collide with the node's declared bool/int parameter types.
        parameters=[{'scene': scene,
                     'randomize': ParameterValue(LaunchConfiguration('randomize'),
                                                 value_type=bool),
                     'seed': ParameterValue(LaunchConfiguration('seed'),
                                            value_type=int)}],
        output='screen',
        # The sim owns the physics; if it dies, the viewer and recorder have
        # nothing to mirror or record, so take the whole launch down with it
        # rather than leaving orphans on the ROS graph.
        on_exit=Shutdown(reason='sim_node exited'),
    )

    viewer_node = Node(
        package='extend_sim',
        executable='viewer_node',
        name='extend_viewer_node',
        parameters=[{'scene': scene}],
        output='screen',
        condition=launch.conditions.IfCondition(use_viewer)
    )

    recorder_node = Node(
        package='extend_recorder',
        executable='recorder_node',
        name='extend_recorder_node',
        parameters=[{'scene': scene}],
        output='screen',
    )

    return LaunchDescription([
        scene_arg,
        DeclareLaunchArgument(
            'use_viewer',
            default_value='true',
            description='Whether to launch the MuJoCo viewer'
        ),
        DeclareLaunchArgument(
            'randomize',
            default_value='false',
            description='Per-episode domain randomization (off by default so the '
                        'deterministic scene stays the benchmark baseline)'
        ),
        DeclareLaunchArgument(
            'seed',
            default_value='-1',
            description='Fixed randomization seed to reproduce one scene; -1 = new seed per reset'
        ),
        OpaqueFunction(function=_check_no_orphan_sim),
        sim_node,
        viewer_node,
        recorder_node,
    ])
