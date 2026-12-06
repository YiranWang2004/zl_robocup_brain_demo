# coding: utf8

import launch
import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def handle_configuration(context, *args, **kwargs):
    # get launch argument 'vision_config_path' and construct paths to vision.yaml and vision_local.yaml
    vision_config_dir = context.perform_substitution(LaunchConfiguration('vision_config_path'))
    vision_config_file = os.path.join(vision_config_dir, 'vision.yaml')
    vision_config_local_file = os.path.join(vision_config_dir, 'vision_local.yaml')

    config_path = os.path.join(os.path.dirname(__file__), '../config')
    config_file = os.path.join(config_path, 'config.yaml')
    config_local_file = os.path.join(config_path, 'config_local.yaml')
    config_home_file = os.path.join(os.path.expanduser('~'), 'agents/soccer/brain.yaml')

    # 参数文件层：按优先级从低到高排列，存在才加载。
    # config_local.yaml / ~/agents/soccer/brain.yaml 都是可选层，缺失时直接跳过——
    # 旧实现无条件把路径塞进 --params-file，缺文件时该层既不能覆盖也没提示，
    # 且 ~/agents/... 这一层在多数机器上并不存在，属于幽灵层。
    param_files = [config_file]
    for layer in (config_local_file, config_home_file):
        if os.path.exists(layer):
            param_files.append(layer)
        else:
            print(f'[brain launch] 跳过不存在的配置层: {layer}')

    # robocup_sim：可选仿真画像（GT 开关、multi_instance、kick_targets/ball_fwd 关闭等）。
    # 默认空 = 行为与历史完全一致；实机禁止与 real_robot:=true 同时使用。
    sim_profile = context.perform_substitution(LaunchConfiguration('sim_profile')).strip()
    real_robot_mode = context.perform_substitution(
        LaunchConfiguration('real_robot')).strip().lower() in ('true', '1')
    if real_robot_mode and sim_profile:
        raise RuntimeError('real_robot:=true 不能与 sim_profile 同时使用（仿真画像不得带入实机）')
    if sim_profile:
        if not os.path.isfile(sim_profile):
            raise RuntimeError(f'sim_profile 不存在: {sim_profile}')
        param_files.append(sim_profile)

    speed_profile = context.perform_substitution(LaunchConfiguration('speed_profile')).strip().lower()
    if speed_profile not in ('config', 'high', 'standard'):
        raise ValueError('speed_profile 只接受 config、high 或 standard')

    print('[brain launch] 参数文件层: ' + ' -> '.join(param_files) + ' -> <launch 内联覆盖>')


    behavior_trees_dir = os.path.join(os.path.dirname(__file__), '../behavior_trees')
    def make_tree_path(name):
        if not name.endswith('.xml'):
            name += '.xml'
        return os.path.join(behavior_trees_dir, name)
    tree = context.perform_substitution(LaunchConfiguration('tree'))
    tree_path = make_tree_path(tree)

    # if there are parameters that are commonly changed for different matches, you can add them here to make it more convenient to modify when launching. For example, you can specify player role, team id, player id, etc. when launching, instead of modifying config.yaml every time before launching.
    config = {
            # The behavior tree file to load, should be placed in src/brain/config/behavior_trees
            "tree_file_path": tree_path,
            "vision_config_path": vision_config_file,
            "vision_config_local_path": vision_config_local_file,
    }

    if speed_profile != 'config':
        # 只覆盖两档配置相差的参数，不用整份低速配置覆盖身份和定位等其他参数。
        source_file = config_file if speed_profile == 'high' else os.path.join(config_path, 'config_low_speed.yaml')
        with open(source_file, encoding='utf-8') as f:
            values = yaml.safe_load(f)['brain_node']['ros__parameters']
        speed_keys = {
            'robot': ('vx_limit', 'vy_limit', 'vtheta_limit',
                      'accel_limit_vx', 'accel_limit_vy', 'accel_limit_vtheta',
                      'decel_limit_vx', 'decel_limit_vy', 'decel_limit_vtheta'),
            'obstacle_avoidance': ('chase_ao_safe_dist', 'avoid_min_clearance_m',
                                   'avoid_speed', 'max_x', 'collision_threshold', 'safe_distance'),
            'zl_io': ('kick_settle_suppress_sec',),
        }
        for group, keys in speed_keys.items():
            for key in keys:
                config[f'{group}.{key}'] = float(values[group][key])
        # 档位覆盖最后生效：standard 强制关闭，不能被 config_local 的高速设置污染。
        config['strategy.assist_fast_return'] = speed_profile == 'high'
        config['strategy.assist_fast_vx_limit'] = 2.2
        print(f'[brain launch] 速度档位: {speed_profile}，来源: {source_file}')

    field_type = context.perform_substitution(LaunchConfiguration('field_type')).strip()
    if field_type:
        if field_type not in ('rcap_large', 'demo_15_7x10', 'adult_size', 'kid_size', 'robo_league'):
            raise ValueError('field_type 只接受 rcap_large、demo_15_7x10、adult_size、kid_size、robo_league')
        config['game.field_type'] = field_type

    role = context.perform_substitution(LaunchConfiguration('role'))
    if not role == '':
        config['game.player_role'] = role
    
    team_id = context.perform_substitution(LaunchConfiguration('team_id'))
    if not team_id == '':
        config['game.team_id'] = int(team_id)

    player_id = context.perform_substitution(LaunchConfiguration('player_id'))
    if not player_id == '':
        config['game.player_id'] = int(player_id)

    robot_name = context.perform_substitution(LaunchConfiguration('robot_name'))
    if not robot_name == '':
        config['robot.robot_name'] = robot_name
        # 多机（仿真）每台一套 zl 命名空间：/{name}/* + /{name}/cmd_vel。
        # 实机一机一图，robot_name 为空，保持默认的 /robot/* + /cmd_vel。
        config['zl_io.topic_ns'] = '/' + robot_name
        config['zl_io.cmd_vel_topic'] = '/' + robot_name + '/cmd_vel'

    odom_source = context.perform_substitution(LaunchConfiguration('odom_source')).strip()
    if odom_source not in ('legacy', 'autoodom', 'vio'):
        raise ValueError('odom_source 只接受 legacy、autoodom 或 vio')
    if odom_source == 'autoodom':
        if robot_name:
            raise ValueError('当前 AutoOdom 旁路入口仅支持单机，不可复用到多机命名空间')
        config['zl_io.odom_topic'] = '/robot/odometry/odom'
        config['zl_io.odom_convention'] = 'consistent'
        config['zl_io.consistent_odom_scale'] = 1.0
    elif odom_source == 'vio':
        if robot_name:
            raise ValueError('当前 VIO 入口仅支持单机，不可复用到多机命名空间')
        vio_topic = context.perform_substitution(LaunchConfiguration('vio_odom_topic')).strip()
        if not vio_topic or not vio_topic.startswith('/'):
            raise ValueError('vio_odom_topic 必须为非空的绝对话题名')
        # 输入需已转换至身体参考点，consistent 不负责相机与身体间的外参转换。
        config['zl_io.odom_topic'] = '/footprint_propagate'
        config['zl_io.odom_convention'] = 'consistent'
        config['zl_io.consistent_odom_scale'] = 1.0

    agent_mode = context.perform_substitution(LaunchConfiguration('agent_mode'))
    if agent_mode in ['true', 'True', '1']:
        config['game.agent_mode'] = True

    sim = context.perform_substitution(LaunchConfiguration('sim'))
    if sim in ['true', 'True', '1']:
        # MuJoCo 不发布 /clock，use_sim_time=True 会导致 get_clock()->now() 冻结在 0，
        # RobotClient 的 intent 节流会丢弃所有运动指令，因此仿真模式也必须关闭
        config['use_sim_time'] = False


    disableCom = context.perform_substitution(LaunchConfiguration('disable_com'))
    if disableCom in ['true', 'True', '1']:
        config['enable_com'] = False

    # 实机每队上场人数：留空沿用旧行为 1（单台）；多台同队必须传实际人数（如 3），
    # 否则 brain 的 liveCount / 角色重分配会按单人计算。仅 real_robot:=true 时生效。
    num_players_raw = context.perform_substitution(LaunchConfiguration('num_players')).strip()
    try:
        num_players = int(num_players_raw) if num_players_raw else 1
    except ValueError:
        num_players = 1
    if not 1 <= num_players <= 11:
        num_players = 1

    if real_robot_mode:
        # 单台实机不使用仿真真值。自动视觉踢球改为 launch 参数控制：
        # 门感知（/robot/perception/target_destination）就绪后可传 true 实测，
        # 默认仍为 false，避免在无门/无球感知时误切踢球模型。
        auto_visual_kick = context.perform_substitution(
            LaunchConfiguration('enable_auto_visual_kick')).strip().lower() in ('true', '1')
        config.update({
            'robot.robot_name': '',
            'game.number_of_players': num_players,
            'ground_truth.enable_pose': False,
            'ground_truth.enable_ball': False,
            'RLVisionKick.enableAutoVisualKick': auto_visual_kick,
            'use_sim_time': False,
        })
        # 真实球门位姿合成（原 goal_pose_synth 节点，2026-11-03 已并入 brain 的 zl_io）。
        # launch 参数只决定开机初值；运行期仍可 ros2 param set /brain_node zl_io.kick_targets_enable false。
        goal_synth = context.perform_substitution(
            LaunchConfiguration('goal_synth')).strip().lower() in ('true', '1')
        config['zl_io.kick_targets_enable'] = goal_synth
        # 可选的触发距离上限覆盖（实机实测时放宽/收窄触发窗；留空沿用 config_local）。
        dist_max_raw = context.perform_substitution(
            LaunchConfiguration('auto_visual_kick_dist_max')).strip()
        if dist_max_raw:
            try:
                config['RLVisionKick.autoVisualKickEnableDistMax'] = float(dist_max_raw)
            except ValueError:
                pass

        # 避障（Chase/Assist 基于深度栅格的绕行）：留空沿用 config.yaml，只有显式
        # true/false 才覆盖。只覆盖 avoid_during_chase（S2 行为），不碰
        # obstacle_avoidance.enable（后者会改变 GoToFreekick 的运动路径）。
        avoidance_raw = context.perform_substitution(
            LaunchConfiguration('enable_avoidance')).strip().lower()
        if avoidance_raw in ('true', '1', 'false', '0'):
            config['obstacle_avoidance.avoid_during_chase'] = avoidance_raw in ('true', '1')

    return [
        Node(
            package ='brain',
            executable='brain_node',
            output='screen',
            parameters=[
                *param_files,
                config
            ]
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('field_type', default_value='',
                              description='场地：留空沿用 YAML（基线 rcap_large 22×14 m，现场配置可覆盖），或指定 demo_15_7x10/adult_size/kid_size/robo_league'),
        DeclareLaunchArgument('speed_profile', default_value='config',
                              description='速度配置：config 沿用配置、high 高速、standard 标准'),
        DeclareLaunchArgument('odom_source', default_value='autoodom',
                              description='里程计入口：legacy 原本体；autoodom V27；vio 视觉里程计'),
        DeclareLaunchArgument('vio_odom_topic', default_value='/footprint_propagate',
                              description='VIO 自洽身体位姿的 Odometry 绝对话题，仅 odom_source:=vio 时使用'),
        DeclareLaunchArgument(
            'real_robot', default_value='false',
            description='单台实机安全配置：无话题后缀、关闭真值注入'
        ),
        DeclareLaunchArgument(
            'enable_auto_visual_kick', default_value='false',
            description='实机是否允许自动视觉踢球（RLVisionKick.enableAutoVisualKick）；'
                        '门感知 target_destination 有数据后再打开'
        ),
        DeclareLaunchArgument(
            'enable_avoidance', default_value='',
            description='实机避障开关（obstacle_avoidance.avoid_during_chase，Chase/Assist 绕行）；'
                        'true/false 显式覆盖，留空沿用 config.yaml'
        ),
        DeclareLaunchArgument(
            'auto_visual_kick_dist_max', default_value='',
            description='实机视觉踢触发距离上限（米）；留空沿用 config_local.yaml'
        ),
        DeclareLaunchArgument(
            'num_players', default_value='',
            description='实机每队上场人数（1~11；留空=1）。多台同队时必须传实际人数（如 3），'
                        '否则 liveCount/角色重分配按单人计算。仅 real_robot:=true 时生效。'
        ),
        DeclareLaunchArgument(
            'goal_synth', default_value='true',
            description='实机是否开机即发布真实球门位姿（zl_io.kick_targets_enable）；'
                        'false 时 zl 侧保持最后一帧/假门'
        ),
        DeclareLaunchArgument(
            'vision_config_path',
            default_value=os.path.join(os.path.dirname(__file__), '../../../../vision/share/vision/config'),
            description='Directory containing vision.yaml and vision_local.yaml'
        ),
        # Parameters that can be provided through ros2 launch brain launch.py param:=value need to be declared here using DeclareLaunchArgument, and then handled in handle_configuration
        DeclareLaunchArgument(
            'tree', 
            default_value='game.xml',
            description='Specify behavior tree file name. DO NOT include full path, file should be in src/brain/config/behavior_trees'
        ),
        DeclareLaunchArgument(
            'role', 
            default_value='',
            description='If you need to override game.player_role in config.yaml, you can specify the parameter role:=striker when launching'
        ),
        DeclareLaunchArgument(
            'team_id',
            default_value='',
            description='Set the team ID, for example team_id:=1'
        ),
        DeclareLaunchArgument(
            'player_id',
            default_value='',
            description='Set the player ID, for example player_id:=2'
        ),
        DeclareLaunchArgument(
            'robot_name',
            default_value='',
            description='Set the robot name, for example robot_name:=robot0'
        ),
        DeclareLaunchArgument(
            'sim',
            default_value='false',
            description='Whether to run in simulation'

        ),
        DeclareLaunchArgument(
            'sim_profile',
            default_value='',
            description='可选仿真画像 YAML 路径（robocup_sim 使用）；默认空，行为不变；'
                        '不得与 real_robot:=true 同时使用'
        ),
        DeclareLaunchArgument(
            'disable_com', 
            default_value='false',
            description='Force disable communication'
        ),
        DeclareLaunchArgument(
            'agent_mode', 
            default_value='false',
            description='Whether to run in agent mode. In agent mode, the robot is controlled by the APP and does not receive commands from the referee or physical controller'
        ),
        OpaqueFunction(function=handle_configuration) # Continue processing in handle_configuration
    ])
