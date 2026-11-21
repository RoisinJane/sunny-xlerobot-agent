"""Local action coordinator. Never opens a serial port or auto-enables on startup."""
import argparse
import json
import math
import time
import uuid
from types import SimpleNamespace

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from action_msgs.msg import GoalStatus
from std_srvs.srv import SetBool, Trigger
from xlerobot_interfaces.action import FetchDeliver, Navigate, Grasp
from xlerobot_interfaces.srv import LocateObject
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs
from rclpy.duration import Duration
from .task_config import load_tasks
from .node import load_config
from .autonomy import near_pose


def stages(config, request):
    recipe = config['grasping']['recipes'].get(request.recipe)
    if not recipe or not recipe['commissioned'] or 'place_points' not in recipe:
        raise ValueError('A commissioned pick-and-place recipe is required')
    waypoints = config['navigation']['waypoints']
    if any(n and n not in waypoints for n in (request.source_waypoint, request.delivery_waypoint)):
        raise ValueError('Unknown recorded waypoint')
    if request.delivery_waypoint:
        if not recipe.get('tray_on_robot', False):
            raise ValueError('Delivery navigation requires a tray fixed to this robot')
        final = dict(recipe['start_pose'])
        final.update(dict(zip(recipe['names'], recipe['place_points'][-1])))
        if not near_pose(final, config['navigation']['travel_pose'], config['navigation']['pose_tolerance']):
            raise ValueError('Placement must end in the validated loaded travel pose')
    result = []
    if request.source_waypoint:
        result.append(('navigation', request.source_waypoint))
    result.append(('grasp', request.recipe))
    if request.delivery_waypoint:
        result.append(('navigation', request.delivery_waypoint))
    return result


class DeliveryNode(Node):
    def __init__(self, config):
        super().__init__('xlerobot_delivery')
        self.config, self.busy, self.used = config, False, set()
        self.current = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.locate = self.create_client(LocateObject, '/xlerobot/locate_object')
        self.enable = self.create_client(SetBool, '/xlerobot/enable')
        self.stop = self.create_client(Trigger, '/xlerobot/stop')
        self.clients = {k: ActionClient(self, t, '/xlerobot/'+k) for k,t in
                        (('navigate', Navigate), ('grasp', Grasp))}
        self.server = ActionServer(self, FetchDeliver, '/xlerobot/fetch_deliver',
            execute_callback=self.execute, goal_callback=self.accept,
            cancel_callback=self.cancel, callback_group=ReentrantCallbackGroup())

    def accept(self, request):
        try:
            if self.busy or not request.request_id or len(request.request_id) > 64 or request.request_id in self.used or len(self.used) >= 10000:
                raise ValueError('Exclusive task and unique bounded request ID required')
            stages(self.config, request)
            if not self.enable.service_is_ready() or not self.stop.service_is_ready():
                raise ValueError('Task bridge unavailable')
            self.busy = True
            self.used.add(request.request_id)
            return GoalResponse.ACCEPT
        except ValueError as exc:
            self.get_logger().warning(str(exc))
            return GoalResponse.REJECT

    def cancel(self, handle):
        if self.current is not None:
            self.current.cancel_goal_async()
        self.stop.call_async(Trigger.Request())
        return CancelResponse.ACCEPT

    async def pause(self):
        future = Future()
        timer = self.create_timer(.05, lambda: future.set_result(True) if not future.done() else None)
        try:
            await future
        finally:
            self.destroy_timer(timer)

    async def wait(self, future, handle, timeout):
        end = time.monotonic()+timeout
        while not future.done():
            if handle.is_cancel_requested:
                raise RuntimeError('Cancelled')
            if time.monotonic() > end:
                raise RuntimeError('Local task stage timed out')
            await self.pause()
        if handle.is_cancel_requested:
            raise RuntimeError('Cancelled')
        return future.result()

    async def verify_tray(self, handle):
        recipe = self.config['grasping']['recipes'][handle.request.recipe]
        began = self.get_clock().now().nanoseconds/1e9
        deadline = time.monotonic()+5.
        while time.monotonic() < deadline:
            if not self.locate.service_is_ready():
                raise RuntimeError('Arrival tray verification service unavailable')
            response = await self.wait(self.locate.call_async(LocateObject.Request(label=recipe['label'])), handle, 3.)
            stamp = response.point.header.stamp.sec + response.point.header.stamp.nanosec/1e9
            now = self.get_clock().now().nanoseconds/1e9
            if response.success and stamp >= began and 0 <= now-stamp <= self.config['perception']['max_age_sec']:
                point = self.tf_buffer.transform(response.point, 'base_link', timeout=Duration(seconds=0.))
                xyz = (point.point.x, point.point.y, point.point.z)
                if math.dist(xyz, recipe['object_placed_m']) > recipe['object_tolerance_m']:
                    raise RuntimeError('Object not in the robot tray at delivery point')
                return
            await self.pause()
        raise RuntimeError('Fresh arrival tray verification timed out')

    async def execute(self, handle):
        result = FetchDeliver.Result(success=False, placed_verified=False)
        try:
            for index, (kind, target) in enumerate(stages(self.config, handle.request)):
                handle.publish_feedback(FetchDeliver.Feedback(phase=f'{index+1}:{kind}:{target}'))
                enabling = self.enable.call_async(SetBool.Request(data=True))
                try:
                    enabled = await self.wait(enabling, handle, 3.)
                except Exception:
                    enabling.add_done_callback(lambda _: self.stop.call_async(Trigger.Request()))
                    raise
                if not enabled.success:
                    raise RuntimeError(enabled.message)
                session = json.loads(enabled.message)['session_id']
                request_id = uuid.uuid4().hex
                if kind == 'navigation':
                    client = self.clients['navigate']
                    goal = Navigate.Goal(session_id=session, request_id=request_id, waypoint=target)
                else:
                    client = self.clients['grasp']
                    goal = Grasp.Goal(session_id=session, request_id=request_id, recipe=target)
                if not client.server_is_ready():
                    raise RuntimeError(f'{kind} action unavailable')
                sent = client.send_goal_async(goal)
                # A late accepted goal must be cancelled if this coordinator has failed.
                abandoned = {'value': False}
                def late(future, flag=abandoned):
                    if flag['value'] and future.result() is not None and future.result().accepted:
                        future.result().cancel_goal_async()
                sent.add_done_callback(late)
                try:
                    self.current = await self.wait(sent, handle, 3.)
                except Exception:
                    abandoned['value'] = True
                    if sent.done():
                        late(sent)
                    raise
                if not self.current.accepted:
                    raise RuntimeError(f'{kind} rejected by local controller')
                outcome = await self.wait(self.current.get_result_async(), handle, 310.)
                self.current = None
                if outcome.status != GoalStatus.STATUS_SUCCEEDED or not outcome.result.success:
                    raise RuntimeError(outcome.result.message)
                if kind == 'grasp':
                    result.placed_verified = outcome.result.placed_verified
                    if not result.placed_verified:
                        raise RuntimeError('Tray placement was not verified')
            if handle.request.delivery_waypoint:
                handle.publish_feedback(FetchDeliver.Feedback(phase='verify_arrival_tray'))
                result.placed_verified = False
                await self.verify_tray(handle)
                result.placed_verified = True
            result.success, result.message = True, 'Configured navigation/pick/place stages completed'
            handle.succeed()
        except Exception as exc:
            if self.current is not None and self.current.accepted:
                self.current.cancel_goal_async()
            result.message = str(exc)
            try:
                stopped = await self.wait(self.stop.call_async(Trigger.Request()),
                                          SimpleNamespace(is_cancel_requested=False), 3.)
                if not stopped.success:
                    result.message += '; stop failed: ' + stopped.message
            except Exception as stop_error:
                result.message += '; stop acknowledgement unavailable: ' + str(stop_error)
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
        finally:
            self.current, self.busy = None, False
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-config', required=True)
    parser.add_argument('--tasks-config', required=True)
    args = parser.parse_args()
    _, limits = load_config(args.robot_config, "readonly", False)
    config = load_tasks(args.tasks_config, limits)
    rclpy.init(args=[])
    node = DeliveryNode(config)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
