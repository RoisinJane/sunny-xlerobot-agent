"""Prepare measured Humble Nav2 parameters from the installed upstream defaults."""
from copy import deepcopy
from pathlib import Path
from .model import SafetyError


def prepare(defaults, tasks, limits, behavior_tree):
    nav = tasks['navigation']
    if not nav['commissioned'] or not nav['geometry_verified'] or not nav['sensor_mount_verified']:
        raise SafetyError('Measured navigation geometry, sensor mounting and commissioning required')
    if nav['footprint_radius_m'] is None or not nav['travel_pose']:
        raise SafetyError('Measured footprint and complete travel pose required')
    p = deepcopy(defaults)
    for section in p.values():
        if isinstance(section, dict) and 'ros__parameters' in section:
            section['ros__parameters']['use_sim_time'] = False
    amcl = p['amcl']['ros__parameters']
    amcl.update(robot_model_type='nav2_amcl::OmniMotionModel', base_frame_id='base_link',
                odom_frame_id='odom', global_frame_id='map', scan_topic='/scan',
                update_min_d=.01, update_min_a=.02)
    controller = p['controller_server']['ros__parameters']
    controller.update(controller_frequency=10., min_x_velocity_threshold=.001,
                      min_y_velocity_threshold=.001, min_theta_velocity_threshold=.001)
    controller['progress_checker'].update(required_movement_radius=.02, movement_time_allowance=20.)
    controller['general_goal_checker'].update(xy_goal_tolerance=.05, yaw_goal_tolerance=.10)
    controller['FollowPath'].update(
        min_vel_x=0., max_vel_x=limits.max_linear_speed, min_vel_y=0., max_vel_y=0.,
        max_vel_theta=limits.max_yaw_speed, min_speed_xy=0., max_speed_xy=limits.max_linear_speed,
        min_speed_theta=0., acc_lim_x=.02, acc_lim_y=.02, acc_lim_theta=.1,
        decel_lim_x=-.02, decel_lim_y=-.02, decel_lim_theta=-.1,
        vx_samples=10, vy_samples=1, vtheta_samples=20, sim_time=2.,
        trans_stopped_velocity=.003, xy_goal_tolerance=.05)
    for name in ('local_costmap', 'global_costmap'):
        cost = p[name][name]['ros__parameters']
        cost.update(use_sim_time=False, robot_base_frame='base_link',
                    robot_radius=nav['footprint_radius_m'])
        cost.pop('footprint', None)
        cost['inflation_layer']['inflation_radius'] = nav['footprint_radius_m']+nav['minimum_clearance_m']
        # Retain static map; measured depth is a front horizontal slice, not 360 coverage.
        layer = 'voxel_layer' if name == 'local_costmap' else 'obstacle_layer'
        cost[layer] = dict(plugin='nav2_costmap_2d::ObstacleLayer', enabled=True,
            observation_sources='scan', scan=dict(topic='/scan', data_type='LaserScan',
            clearing=True, marking=True, raytrace_max_range=3., obstacle_max_range=2.5,
            raytrace_min_range=.15, obstacle_min_range=.15, max_obstacle_height=2.))
    bt = p['bt_navigator']['ros__parameters']
    bt.update(robot_base_frame='base_link', odom_topic='/odom',
              default_nav_to_pose_bt_xml=str(behavior_tree))
    smooth = p['velocity_smoother']['ros__parameters']
    smooth.update(smoothing_frequency=20., feedback='OPEN_LOOP', velocity_timeout=.2,
                  max_velocity=[limits.max_linear_speed, 0., limits.max_yaw_speed],
                  min_velocity=[0., 0., -limits.max_yaw_speed],
                  max_accel=[.02, .02, .1], max_decel=[-.02, -.02, -.1])
    return p
