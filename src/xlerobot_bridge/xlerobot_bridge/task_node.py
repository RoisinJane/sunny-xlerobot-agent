"""Single-executor navigation and fixed-object pickup actions on the real bridge."""
import argparse
import json
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, StaticTransformBroadcaster
import tf2_geometry_msgs  # Register PointStamped transformations.

from xlerobot_interfaces.action import Navigate, Grasp, ArmTrajectory
from xlerobot_interfaces.srv import LocateObject
from .autonomy import PlanarOdometry, near_pose
from .control import IO_ERRORS
from .model import HEAD, LEFT, RIGHT, SafetyError
from .kinematics import ServoMap
from dataclasses import asdict
from .autonomy import JointPath
from .node import BridgeNode
from .task_config import load_tasks


def quaternion(roll=0., pitch=0., yaw=0.):
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    return (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
            cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class TaskBridgeNode(BridgeNode):
    def __init__(self, controller, spec_path, runtime_mode, config_path):
        self.task_config = load_tasks(config_path, controller.limits)
        self.job = None
        self.reserved = False
        self.odom = PlanarOdometry(controller.limits.loop_timeout)
        self.scan_at = None
        self.scan_clearance = None
        self.nav_client = None
        self.nav_type = None
        self._task_servers = []
        super().__init__(controller, spec_path, runtime_mode)
        try:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.tf_broadcaster = TransformBroadcaster(self)
            self.static_broadcaster = StaticTransformBroadcaster(self)
            self.odom_publisher = self.create_publisher(Odometry, '/odom', 10)
            self.create_subscription(Twist, '/xlerobot/nav_cmd_vel', self.on_velocity, 1)
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.create_service(Trigger, 'get_autonomy_status', self.autonomy_status)
            self.perception = self.create_client(LocateObject, '/xlerobot/locate_object')
            # Base bridge remains usable while optional system Nav2 packages are absent.
            try:
                from nav2_msgs.action import NavigateToPose
                self.nav_type = NavigateToPose
                self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
            except ImportError:
                self.get_logger().warning('nav2_msgs is not installed; navigation will reject goals')
            group = ReentrantCallbackGroup()
            for kind, action_type, topic in (
                    ('navigation', Navigate, 'navigate'), ('grasp', Grasp, 'grasp'),
                    ('trajectory', ArmTrajectory, 'arm_trajectory')):
                self._task_servers.append(ActionServer(
                    self, action_type, topic, execute_callback=self.execute,
                    goal_callback=lambda request, k=kind: self.accept(k, request),
                    cancel_callback=self.cancel, callback_group=group))
            self.publish_camera_mount()
        except Exception:
            self.destroy_node()
            raise

    def head_locked(self):
        actual = self.controller.status()['joints_normalized'] or {}
        nav = self.task_config['navigation']
        expected = {n: nav['travel_pose'][n] for n in HEAD if n in nav['travel_pose']}
        return len(expected) == 2 and near_pose(actual, expected, nav['pose_tolerance'])

    def problems(self, kind):
        nav = self.task_config['navigation']
        status = self.controller.status()
        errors = []
        if status['state'] not in ('disabled', 'enabled'):
            errors.append('Motor feedback unavailable or faulted')
        if kind == 'trajectory':
            if not self.task_config['trajectory']['commissioned']:
                errors.append('Whole-arm trajectory commissioning required')
            return errors
        if not nav['sensor_mount_verified'] or not self.head_locked():
            errors.append('Measured camera mount and locked head pose required')
        if kind == 'navigation':
            if nav['camera_mount_rpy'] is None or any(abs(v) > math.radians(5) for v in nav['camera_mount_rpy'][:2]):
                errors.append('Front depth-scan navigation requires a near-horizontal measured camera pose')
            if not nav['commissioned'] or not nav['geometry_verified'] or nav['footprint_radius_m'] is None:
                errors.append('Navigation geometry/footprint commissioning required')
            if not near_pose(status['joints_normalized'] or {}, nav['travel_pose'], nav['pose_tolerance']):
                errors.append('Robot must remain in the complete taught travel pose')
            if self.odom.last_time is None or self.odom.lost:
                errors.append('Continuous measured odometry unavailable; restart/relocalize after a gap')
            if not self.nav_client or not self.nav_client.server_is_ready():
                errors.append('Nav2 NavigateToPose action server unavailable')
            if self.scan_at is None or time.monotonic() - self.scan_at > nav['scan_timeout_sec']:
                errors.append('No fresh obstacle scan transformed into base_link')
            elif self.scan_clearance is None or self.scan_clearance < nav['minimum_clearance_m']:
                errors.append('Obstacle too close or depth coverage invalid')
            try:
                transform = self.tf_buffer.lookup_transform('map', 'base_link', Time())
                age = self.get_clock().now().nanoseconds/1e9 - stamp_seconds(transform.header.stamp)
                if not -1. <= age <= 1.:
                    errors.append('Map localization transform is stale')
            except Exception:
                errors.append('map -> base_link transform unavailable')
        elif not self.perception.service_is_ready():
            errors.append('Object localization service unavailable')
        return errors

    def autonomy_status(self, request, response):
        response.success = True
        response.message = json.dumps({
            'navigation_blockers': self.problems('navigation'),
            'grasp_blockers': self.problems('grasp'),
            'trajectory_blockers': self.problems('trajectory'),
            'waypoints': list(self.task_config['navigation']['waypoints']),
            'recipes': {n: r['commissioned'] for n, r in self.task_config['grasping']['recipes'].items()},
            'motion_writable': self.controller.writable,
            'state': self.controller.mode,
            'active_task': None if not self.job else {k: self.job[k] for k in ('kind', 'phase', 'request_id')},
        })
        return response

    def get_spec(self, request, response):
        response = super().get_spec(request, response)
        import yaml
        spec = yaml.safe_load(response.message)
        spec['runtime']['task_layer'] = True
        spec['runtime']['autonomy_status_service'] = '/xlerobot/get_autonomy_status'
        response.message = yaml.safe_dump(spec, sort_keys=False, allow_unicode=True)
        return response

    def accept(self, kind, request):
        try:
            if (self.job or self.reserved or self.controller.active or not self.controller.writable
                    or self.controller.mode != 'enabled' or request.session_id != self.controller.session_id
                    or not request.session_id or request.request_id in self.controller.used_ids):
                raise SafetyError('Task requires enabled current session and exclusive controller')
            self.controller._request(request.session_id, request.request_id)
            if kind == 'grasp' and (len(request.request_id) > 74 or request.request_id+'_place' in self.controller.used_ids):
                raise SafetyError('Grasp ID must leave room for a unique placement stage')
            errors = self.problems(kind)
            if errors:
                raise SafetyError('; '.join(errors))
            if kind == 'navigation':
                if request.waypoint not in self.task_config['navigation']['waypoints']:
                    raise SafetyError('Unknown locally recorded waypoint')
                if not self.controller.limits.allow_base:
                    raise SafetyError('Base is disabled locally')
            elif kind == 'trajectory':
                self.trajectory_path(request)
            else:
                recipe = self.task_config['grasping']['recipes'].get(request.recipe)
                if not recipe or not recipe['commissioned']:
                    raise SafetyError('Unknown or uncommissioned grasp recipe')
                if not near_pose(self.controller.observation.joints, recipe['start_pose'], 1.):
                    raise SafetyError('Not at the complete taught grasp start pose')
                if any(abs(v) > .01 for v in self.controller.observation.base_velocity):
                    raise SafetyError('Base must be stationary for grasping')
            self.reserved = True
            return GoalResponse.ACCEPT
        except (SafetyError, KeyError) as error:
            self.get_logger().warning(f'{kind} rejected: {error}')
            return GoalResponse.REJECT

    async def execute(self, handle):
        kind = ('navigation' if isinstance(handle.request, Navigate.Goal) else
                'trajectory' if isinstance(handle.request, ArmTrajectory.Goal) else 'grasp')
        job = {'kind': kind, 'request_id': handle.request.request_id, 'handle': handle,
               'future': Future(), 'phase': 'starting', 'began': time.monotonic(),
               'sequence_completed': False, 'distance': 0., 'nav_handle': None}
        self.job, self.reserved = job, False
        try:
            if kind == 'navigation':
                nav = self.task_config['navigation']
                self.controller.start_navigation(handle.request.session_id, job['request_id'], nav['max_duration_sec'])
                pose = nav['waypoints'][handle.request.waypoint]
                goal = self.nav_type.Goal()
                goal.pose.header.frame_id = 'map'
                goal.pose.header.stamp = self.get_clock().now().to_msg()
                goal.pose.pose.position.x, goal.pose.pose.position.y = float(pose['x']), float(pose['y'])
                goal.pose.pose.orientation.z = math.sin(pose['yaw']/2)
                goal.pose.pose.orientation.w = math.cos(pose['yaw']/2)
                job['phase'] = 'sending'
                job['nav_sent'] = self.nav_client.send_goal_async(
                    goal, feedback_callback=lambda feedback: job.update(distance=float(feedback.feedback.distance_remaining)))
                job['nav_sent'].add_done_callback(lambda future: self.nav_sent(job, future))
            elif kind == 'trajectory':
                names, points = self.trajectory_path(handle.request)
                job['names'] = names
                self.controller.execute_taught_path(handle.request.session_id, job['request_id'],
                                                   names, points, list(handle.request.times_sec))
                job['phase'] = 'executing'
            else:
                # Validate session/ID now, before the asynchronous perception call.
                self.controller._request(handle.request.session_id, job['request_id'])
                job['recipe'] = self.task_config['grasping']['recipes'][handle.request.recipe]
                self.begin_perception(job, 'verify_before')
        except Exception as error:
            self.finish(False, str(error))
        return await job['future']

    def servo_map(self):
        return ServoMap({n: asdict(c) for n, c in self.controller.backend._calibration.items()})

    def trajectory_path(self, request):
        if request.arm not in ('left', 'right'):
            raise SafetyError('arm must be left or right')
        names = LEFT if request.arm == 'left' else RIGHT
        flat = request.positions_native_rad_flat
        if not request.times_sec or len(flat) != 6*len(request.times_sec):
            raise SafetyError('Each waypoint needs all six arm motor native angles')
        servo = self.servo_map()
        points = [[servo.from_native_radians(n, v) for n, v in zip(names, flat[i:i+6])]
                  for i in range(0, len(flat), 6)]
        JointPath(self.controller.observation.joints, names, points,
                  list(request.times_sec), self.controller.limits)
        if any(abs(v) > .01 for v in self.controller.observation.base_velocity):
            raise SafetyError('Base must be stationary for arm trajectories')
        return names, points

    def nav_sent(self, job, future):
        try:
            handle = future.result()
            if self.job is not job:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.finish(False, 'Nav2 rejected the goal')
                return
            job.update(nav_handle=handle, nav_result=handle.get_result_async(), phase='navigating')
        except Exception as error:
            if self.job is job:
                self.finish(False, f'Nav2 transport error: {error}')

    def cancel(self, handle):
        if self.job and self.job['handle'] is handle:
            self.job['cancelled'] = True
            try:
                self.controller.stop('Task cancellation requested')
            except IO_ERRORS:
                pass
            return CancelResponse.ACCEPT
        return CancelResponse.REJECT

    def begin_perception(self, job, phase):
        job.update(phase=phase, phase_at=time.monotonic(),
                   phase_stamp=self.get_clock().now().nanoseconds/1e9, locate=None)

    def perception_tick(self, job):
        if time.monotonic() - job['phase_at'] > 5.:
            raise SafetyError('Fresh unambiguous depth verification timed out')
        # Require an image captured after this phase (particularly after the lift).
        if job['locate'] is None:
            if time.monotonic() - job['phase_at'] < .15:
                return
            job['locate'] = self.perception.call_async(LocateObject.Request(label=job['recipe']['label']))
            return
        if not job['locate'].done():
            return
        result = job['locate'].result()
        job['locate'] = None
        if not result.success or stamp_seconds(result.point.header.stamp) < job['phase_stamp']:
            return
        age = self.get_clock().now().nanoseconds/1e9 - stamp_seconds(result.point.header.stamp)
        if not 0 <= age <= self.task_config['perception']['max_age_sec']:
            return
        point = self.tf_buffer.transform(result.point, 'base_link', timeout=Duration(seconds=0.))
        observed = (point.point.x, point.point.y, point.point.z)
        key = {'verify_before': 'object_before_m', 'verify_after': 'object_after_m',
               'verify_placed': 'object_placed_m'}[job['phase']]
        if math.dist(observed, job['recipe'][key]) > job['recipe']['object_tolerance_m']:
            raise SafetyError(f'Object is outside taught {key} verification volume')
        if job['phase'] == 'verify_before':
            recipe = job['recipe']
            if not near_pose(self.controller.observation.joints, recipe['start_pose'], 1.):
                raise SafetyError('Start pose changed during perception')
            self.controller.execute_taught_path(job['handle'].request.session_id, job['request_id'],
                                               recipe['names'], recipe['points'], recipe['times_sec'])
            job['phase'] = 'executing'
        elif job['phase'] == 'verify_after' and 'place_points' in job['recipe']:
            recipe = job['recipe']
            self.controller.execute_taught_path(job['handle'].request.session_id, job['request_id'] + '_place',
                                               recipe['names'], recipe['place_points'], recipe['place_times_sec'])
            job['phase'] = 'placing'
            job['sequence_completed'] = False
        elif job['phase'] == 'verify_placed':
            self.finish(True, 'Pick and place sequence completed; fresh depth verifies the tray region',
                        verified=True, placed=True)
        else:
            self.finish(True, 'Taught pickup completed; fresh depth locates the object in the lifted volume', verified=True)

    def task_tick(self):
        job = self.job
        if not job:
            return
        try:
            if job.get('cancelled') or job['handle'].is_cancel_requested:
                self.finish(False, 'Cancelled', cancelled=True)
                return
            if self.controller.mode != 'enabled':
                raise SafetyError(self.controller.fault or 'Motion session stopped')
            if job['kind'] != 'trajectory' and not self.head_locked():
                raise SafetyError('Head moved away from calibrated camera pose')
            if job['kind'] == 'navigation':
                errors = self.problems('navigation')
                if errors:
                    raise SafetyError('; '.join(errors))
                if job['phase'] == 'navigating' and job['nav_result'].done():
                    result = job['nav_result'].result()
                    success = result.status == GoalStatus.STATUS_SUCCEEDED
                    self.controller.finish_navigation(success, 'Nav2 completed' if success else 'Nav2 failed')
                    success = success and self.controller.mode == 'enabled' and self.controller.last_result['outcome'] == 'completed'
                    self.finish(success, 'Nav2 reached the named pose' if success else 'Nav2 did not reach the pose')
                    return
                feedback = Navigate.Feedback(phase=job['phase'], distance_remaining=job['distance'])
            elif job['kind'] == 'trajectory':
                result = self.controller.last_result
                if result and result['request_id'] == job['request_id'] and result['outcome'] != 'running':
                    self.finish(result['outcome'] == 'completed', result['message'])
                    return
                feedback = ArmTrajectory.Feedback(phase=job['phase'], elapsed_sec=time.monotonic()-job['began'])
            else:
                if any(abs(v) > .01 for v in self.controller.observation.base_velocity):
                    raise SafetyError('Unexpected base motion during grasp')
                recipe = job['recipe']
                fixed = {n: v for n, v in recipe['start_pose'].items() if n not in recipe['names']}
                if not near_pose(self.controller.observation.joints, fixed, 1.):
                    raise SafetyError('Non-task joints moved during grasp')
                if job['phase'].startswith('verify_'):
                    self.perception_tick(job)
                elif job['phase'] in ('executing', 'placing'):
                    placing = job['phase'] == 'placing'
                    result = self.controller.last_result
                    expected_id = job['request_id'] + ('_place' if placing else '')
                    if result and result['request_id'] == expected_id and result['outcome'] != 'running':
                        if result['outcome'] != 'completed':
                            raise SafetyError(result['message'])
                        job['sequence_completed'] = True
                        self.begin_perception(job, 'verify_placed' if placing else 'verify_after')
                feedback = Grasp.Feedback(phase=job['phase'], stage_index=0)
            if self.job is job:
                job['handle'].publish_feedback(feedback)
        except Exception as error:
            self.finish(False, str(error))

    def finish(self, success, message, *, cancelled=False, verified=False, placed=False):
        job = self.job
        if not job:
            return
        if job['nav_handle'] is not None and not success:
            job['nav_handle'].cancel_goal_async()
        try:
            self.controller.stop('Autonomous task finished')
        except IO_ERRORS as error:
            success, message = False, f'{message}; stop failed: {error}'
        if job['kind'] == 'navigation':
            result = Navigate.Result(success=success, message=message)
        elif job['kind'] == 'trajectory':
            servo = self.servo_map()
            values = [float(servo.native_radians(n, self.controller.observation.joints[n])) for n in job.get('names', ())]
            result = ArmTrajectory.Result(success=success, message=message, final_native_rad=values)
        else:
            result = Grasp.Result(success=success, placed_verified=placed, sequence_completed=job['sequence_completed'],
                                  object_verified=verified, message=message)
        if cancelled and job['handle'].is_cancel_requested:
            job['handle'].canceled()
        elif success:
            job['handle'].succeed()
        else:
            job['handle'].abort()
        self.job = None
        job['future'].set_result(result)

    def move_joints(self, request, response):
        if self.job or self.reserved:
            response.accepted, response.message = False, 'Autonomous task owns the controller'
            return response
        return super().move_joints(request, response)

    def move_base(self, request, response):
        if self.job or self.reserved:
            response.accepted, response.message = False, 'Autonomous task owns the controller'
            return response
        return super().move_base(request, response)

    def on_velocity(self, message):
        if not self.job or self.job['kind'] != 'navigation' or self.job['phase'] != 'navigating':
            return
        # Initial sensor coverage is front-only. Never drive sideways or backwards blind.
        if (message.linear.x < 0 or abs(message.linear.y) > 1e-6
                or any(abs(v) > 1e-6 for v in (message.linear.z, message.angular.x, message.angular.y))):
            self.controller.trip('Front-depth navigation permits only forward translation and yaw')
            return
        self.controller.update_navigation_velocity((message.linear.x, message.linear.y, message.angular.z))

    def on_scan(self, message):
        try:
            nav = self.task_config['navigation']
            age = self.get_clock().now().nanoseconds/1e9 - stamp_seconds(message.header.stamp)
            if not 0 <= age <= nav['scan_timeout_sec'] or not nav['sensor_mount_verified']:
                return
            valid = [(i, r) for i, r in enumerate(message.ranges)
                     if math.isfinite(r) and message.range_min <= r <= message.range_max]
            if len(valid) < max(3, .8 * len(message.ranges)):
                self.scan_clearance = None
                return
            transform = self.tf_buffer.lookup_transform('base_link', message.header.frame_id,
                                                        Time.from_msg(message.header.stamp))
            from geometry_msgs.msg import PointStamped
            distances = []
            for i, r in valid:
                angle = message.angle_min + i * message.angle_increment
                p = PointStamped()
                p.point.x, p.point.y = r * math.cos(angle), r * math.sin(angle)
                p = tf2_geometry_msgs.do_transform_point(p, transform)
                distances.append(math.hypot(p.point.x, p.point.y))
            self.scan_clearance = min(distances) - (nav['footprint_radius_m'] or 0.)
            self.scan_at = time.monotonic()
        except Exception:
            self.scan_clearance = None

    def publish_camera_mount(self):
        nav = self.task_config['navigation']
        if not nav['sensor_mount_verified']:
            return
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id, transform.child_frame_id = 'base_link', 'camera_link'
        xyz = nav['camera_mount_xyz']
        transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = map(float, xyz)
        q = quaternion(*nav['camera_mount_rpy'])
        transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z, transform.transform.rotation.w = q
        self.static_broadcaster.sendTransform(transform)

    def tick(self):
        # Guard tasks before the motor write. Feedback/velocity timeout is enforced again in Controller.
        if hasattr(self, 'tf_buffer'):
            self.task_tick()
        super().tick()
        if not hasattr(self, 'odom_publisher') or not self.task_config['navigation']['geometry_verified']:
            return
        status = self.controller.status()
        if status['state'] not in ('disabled', 'enabled') or status['feedback_age_sec'] is None:
            self.odom.lost = self.odom.last_time is not None
            return
        if not self.odom.update(self.controller.observed_at, status['base_velocity_si']):
            return
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.odom.x, self.odom.y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(self.odom.yaw/2), math.cos(self.odom.yaw/2)
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = map(float, status['base_velocity_si'])
        # Conservative nominal uncertainty; this is wheel dead reckoning, not fused localization.
        for i in (0, 7, 35):
            msg.pose.covariance[i] = .05 + .01 * math.hypot(self.odom.x, self.odom.y)
            msg.twist.covariance[i] = .05
        for i in (14, 21, 28):
            msg.pose.covariance[i] = msg.twist.covariance[i] = 1e6
        self.odom_publisher.publish(msg)
        tf = TransformStamped(header=msg.header, child_frame_id='base_link')
        tf.transform.translation.x, tf.transform.translation.y = self.odom.x, self.odom.y
        tf.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(tf)

    def destroy_node(self):
        if self.job:
            self.finish(False, 'Task node shutdown')
        for server in self._task_servers:
            server.destroy()
        return super().destroy_node()


def main(args=None):
    import sys
    from . import node
    parser = argparse.ArgumentParser(add_help=False)
    share = Path(get_package_share_directory('xlerobot_bridge'))
    parser.add_argument('--tasks-config', default=str(share/'config/autonomy.yaml'))
    options, remaining = parser.parse_known_args(sys.argv[1:] if args is None else args)
    node.main(remaining, node_class=lambda controller, spec, mode: TaskBridgeNode(
        controller, spec, mode, options.tasks_config))


if __name__ == '__main__':
    main()
