"""Mutually exclusive PICO stack. Reuse the installed HM model and scene, without JTC."""
import os
from pathlib import Path
import runpy
import shutil
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.logging import launch_config
from launch_ros.actions import Node

from openarm_vr.calibrate import load_calibration
from openarm_vr.follow import JOINTS, SIDES, FINGERS
from openarm_vr.home import READY
from openarm_vr.preview_ik import PreviewIK


def make_robot(hm, context, mode, fingers):
    real = mode == 'real'
    if mode not in ('real', 'preview', 'simulate') or (real and os.getenv('PICO_CONFIRMED') != 'true'):
        raise ValueError('使用 phase5_pico 启动入口选择模式并确认真机')
    context.launch_configurations.update(confirm='true' if real else 'false',
                                         gravity_scale='1.0' if real else '0.0')
    gains = yaml.safe_load((hm['MODEL'] / 'config/arm/hm_control_gains.yaml').read_text())
    xml = hm['_hm_description'](context, 'execute' if real else 'read_only', gains)
    if mode == 'preview' or (real and not fingers):
        return xml
    root = ET.fromstring(xml)
    control = root.find('ros2_control')
    hw = control.find('hardware')
    if fingers:
        for name in FINGERS.values():
            joint = control.find(f"joint[@name='{name}']")
            ET.SubElement(joint, 'command_interface', name='position')
    if real:
        calibration = load_calibration(Path(__file__).resolve().parent / 'grippers.local.json')
        ET.SubElement(hw, 'param', name='pico_grippers').text = 'calibrated'
        for side, points in calibration.items():
            for key, value in points.items():
                ET.SubElement(hw, 'param', name=f'{side}_{key}').text = str(value)
        return ET.tostring(root, encoding='unicode')
    hw.clear()
    ET.SubElement(hw, 'plugin').text = 'mock_components/GenericSystem'
    for joint in control.findall('joint'):
        for interface in joint.findall('state_interface'):
            value = READY.get(joint.get('name'), 0.) if interface.get('name') == 'position' else 0.
            ET.SubElement(interface, 'param', name='initial_value').text = str(value)
    xml = ET.tostring(root, encoding='unicode')
    if 'OpenArmHM' in xml or 'can_interface' in xml:
        raise ValueError('模拟模式禁止加载真机接口')
    return xml


def actions(context):
    mode = os.environ['PICO_MODE']
    host, port = os.environ['PICO_HOST'], os.environ['PICO_PORT']
    hm = runpy.run_path(str(Path(share('openarm_bimanual_moveit_config')) / 'launch/hm_v10.launch.py'))
    fingers = mode != 'preview' and os.environ['PICO_GRIPPERS'] == '1'
    description = make_robot(hm, context, mode, fingers)
    PreviewIK(description)  # resolve all frames and bounds before ros2_control starts
    log = Path(launch_config.log_dir)
    urdf = log / 'v10.urdf'
    urdf.write_text(description)
    # MoveIt is a scene checker and visualization source, never a competing executor.
    params = hm['_moveit_params'](description, False)
    controller_file = Path(share('openarm_bringup')) / 'config/controllers/openarm_bimanual_controllers.yaml'
    cfg = yaml.safe_load(controller_file.read_text())
    names = ['joint_state_broadcaster']
    if mode != 'preview':
        for side in SIDES:
            name = side + '_forward_position_controller'
            if cfg[name]['ros__parameters']['joints'] != list(JOINTS[side]):
                raise ValueError('错误的控制器关节顺序 ' + name)
            names.append(name)
    cm = cfg['controller_manager']['ros__parameters']
    if fingers:
        for side in SIDES:
            name = side + '_gripper_forward_position_controller'
            cm[name] = {'type': 'forward_command_controller/ForwardCommandController'}
            cfg[name] = {'ros__parameters': {'joints': [FINGERS[side]], 'interface_name': 'position'}}
            names.append(name)
    config = {'controller_manager': {'ros__parameters': {n: cm[n] for n in ['update_rate', *names]}}}
    config.update({n: cfg[n] for n in names if n in cfg})
    controllers = log / 'pico_controllers.yaml'
    controllers.write_text(yaml.safe_dump(config))
    topic = '/openarm_hm/robot_description'
    remaps = [('robot_description', topic)]
    manager = Node(package='controller_manager', executable='ros2_control_node', parameters=[str(controllers)],
                   remappings=[('~/robot_description', topic)], output='both')
    preload = ' '.join(filter(None, [os.getenv('LD_PRELOAD'), 'libmoveit_simple_controller_manager.so']))
    receiver = ExecuteProcess(cmd=[os.environ['PICO_PYTHON'], '-u', '-m', 'openarm_vr.receiver',
                                   '--host', host, '--port', port, '--urdf', str(urdf),
                                   '--assets', str(hm['DESCRIPTION']), '--log-dir', str(log)], output='screen')
    control = ExecuteProcess(cmd=['/usr/bin/python3', '-u', '-m', 'openarm_vr.control', '--mode', mode,
                                  '--urdf', str(urdf), '--scale', os.environ['PICO_SCALE'],
                                  '--log-dir', str(log)] + (['--grippers'] if fingers else []), output='screen')
    required = [
        receiver,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}], remappings=remaps, output='log'),
        Node(package='moveit_ros_move_group', executable='move_group',
             additional_env={'LD_PRELOAD': preload}, parameters=[params], remappings=remaps, output='log'),
        manager,
    ]
    if os.environ['PICO_RVIZ'] == '1':
        # Keep the display-only URDF and the target TF tree out of MoveIt and HM.
        app = Path(__file__).resolve().parent
        visual = ET.fromstring(description)
        visual.remove(visual.find('ros2_control'))
        runpy.run_path(str(app.parent / 'phase2_rviz/view_model.py'))['prepare_view'](visual)
        rviz = log / 'vr.rviz'
        shutil.copyfile(app / 'openarm_vr/vr.rviz', rviz)
        required.extend([
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 name='pico_preview_tf', output='log',
                 parameters=[{'robot_description': ET.tostring(visual, encoding='unicode'),
                              'frame_prefix': 'pico_goal/', 'publish_frequency': 40.0}],
                 remappings=[('joint_states', '/openarm/vr/visual_joints'),
                             ('robot_description', '/openarm/vr/visual_description')]),
            Node(package='tf2_ros', executable='static_transform_publisher', output='log',
                 name='pico_preview_origin', arguments=['--frame-id', 'world',
                                                       '--child-frame-id', 'pico_goal/world']),
            Node(package='rviz2', executable='rviz2', arguments=['-d', str(rviz)], output='log'),
        ])
    if os.environ['PICO_PANEL'] == '1':
        required.append(ExecuteProcess(cmd=['/usr/bin/python3', '-m', 'openarm_vr.panel',
                                            '--url', f'https://{host}:{port}', '--mode', mode], output='screen'))
    spawner = Node(package='controller_manager', executable='spawner', output='screen',
                   arguments=names + ['-c', '/controller_manager', '--controller-manager-timeout', '15'])

    def start_control(event, ctx):
        if ctx.is_shutdown:
            return []
        if event.returncode != 0:
            return [Shutdown(reason='PICO controller startup failed')]
        return [control]

    def fault(event):
        return hm['_hm_fault'](event, False)

    handlers = [RegisterEventHandler(OnProcessExit(target_action=n, on_exit=hm['_on_exit']))
                for n in [*required, control]]
    handlers += [
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=start_control)),
        RegisterEventHandler(OnProcessIO(target_action=manager, on_stdout=fault, on_stderr=fault)),
    ]
    return [*handlers, *required, spawner]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=actions)])
