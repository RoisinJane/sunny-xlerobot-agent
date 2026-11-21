from types import SimpleNamespace as NS
from pathlib import Path
import time
import numpy as np
import pytest
import yaml
from rclpy.task import Future
from geometry_msgs.msg import PointStamped
from xlerobot_interfaces.srv import LocateObject
from xlerobot_bridge.task_node import TaskBridgeNode
from xlerobot_bridge.task_config import load_tasks
from xlerobot_bridge.delivery import stages
from xlerobot_bridge.control import Controller, Limits
from xlerobot_bridge.model import JOINTS, RIGHT, SafetyError
from fake_backend import FakeBackend
from test_control import Clock


def recipe():
    start = dict.fromkeys(JOINTS, 0.)
    start[RIGHT[-1]] = 5.
    return dict(commissioned=True, names=list(RIGHT), start_pose=start,
        points=[[1.,1.,1.,1.,1.,0.]], times_sec=[3.],
        place_points=[[0.,0.,0.,0.,0.,5.]], place_times_sec=[3.],
        object_before_m=[.3,0,.3], object_after_m=[.3,0,.4], object_placed_m=[.4,0,.3],
        object_tolerance_m=.01, label='orange')


def test_complete_arm_path_exceeds_jog_envelope_without_changing_jog_limits():
    b, clock = FakeBackend(), Clock()
    c = Controller(b, Limits(), writable=True, clock=clock)
    c.connect(); c.enable()
    c.execute_taught_path(c.session_id, 'whole', list(RIGHT), [[12.]*6], [5.])
    for _ in range(103): clock.advance(); c.tick()
    assert c.last_result['outcome'] == 'completed'
    assert b.read().joints[RIGHT[0]] == pytest.approx(12)
    assert c.limits.max_joint_delta == 5
    c.close()


def test_arm_path_refuses_partial_arm_and_moving_base():
    b, clock = FakeBackend(), Clock()
    c = Controller(b, Limits(), writable=True, clock=clock)
    c.connect(); c.enable()
    with pytest.raises(SafetyError): c.execute_taught_path(c.session_id, 'partial', [RIGHT[0]], [[1.]], [2.])
    c.execute_taught_path(c.session_id, 'whole', list(RIGHT), [[1.]*6], [2.])
    b._velocity = (.02,0.,0.)
    clock.advance(); c.tick()
    assert c.mode == 'fault'
    c.close()


def test_pick_place_config_rejects_overlapping_held_and_tray_regions(tmp_path):
    source = Path(__file__).parents[1]/'config/autonomy.yaml'
    data = yaml.safe_load(source.read_text())
    data['grasping']['recipes']['orange'] = recipe()
    file = tmp_path/'tasks.yaml'; file.write_text(yaml.safe_dump(data))
    assert load_tasks(file, Limits())['grasping']['recipes']['orange']['label'] == 'orange'
    data['grasping']['recipes']['orange']['object_placed_m'] = [.3,0,.4]
    file.write_text(yaml.safe_dump(data))
    with pytest.raises(SafetyError, match='Held and placed'): load_tasks(file, Limits())


def test_delivery_never_drives_away_from_an_external_tray():
    r = recipe()
    config = dict(grasping={'recipes': {'orange':r}}, navigation={
        'waypoints': {'table':{}, 'person':{}}, 'travel_pose':r['start_pose'], 'pose_tolerance':1.})
    request = NS(recipe='orange', source_waypoint='table', delivery_waypoint='')
    assert stages(config,request) == [('navigation','table'),('grasp','orange')]
    request.delivery_waypoint = 'person'
    with pytest.raises(ValueError, match='tray fixed'): stages(config,request)
    r['tray_on_robot'] = True
    assert stages(config,request)[-1] == ('navigation','person')
    r['place_points'][-1][0] = 20.
    with pytest.raises(ValueError, match='travel pose'): stages(config,request)


def test_pick_place_perception_phase_transitions_and_freshness():
    calls, finished = [], []
    r = recipe()
    node = NS(task_config={'perception':{'max_age_sec':.5}},
        controller=NS(observation=NS(joints=r['start_pose']),
                      execute_taught_path=lambda *a: calls.append(a)),
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=101_000_000_000)),
        tf_buffer=NS(transform=lambda point, *a, **k: point),
        finish=lambda *a, **kw: finished.append((a,kw)))
    job = dict(phase='verify_before', phase_at=time.monotonic(), phase_stamp=100.8,
               recipe=r, handle=NS(request=NS(session_id='session')), request_id='orange')
    def observation(xyz, stamp=101):
        response = LocateObject.Response(success=True)
        response.point.header.stamp.sec = stamp
        response.point.point.x, response.point.point.y, response.point.point.z = map(float, xyz)
        future = Future(); future.set_result(response); job['locate'] = future
    observation(r['object_before_m'], 100)
    TaskBridgeNode.perception_tick(node,job)
    assert not calls
    observation(r['object_before_m'])
    TaskBridgeNode.perception_tick(node,job)
    assert job['phase'] == 'executing' and calls[-1][1] == 'orange'
    job['phase'] = 'verify_after'; observation(r['object_after_m'])
    TaskBridgeNode.perception_tick(node,job)
    assert job['phase'] == 'placing' and calls[-1][1] == 'orange_place'
    assert not finished
    job['phase'] = 'verify_placed'; observation(r['object_placed_m'])
    TaskBridgeNode.perception_tick(node,job)
    assert finished[-1][1]['placed'] is True


def test_arm_action_real_ros_transport_without_hardware(tmp_path):
    import rclpy
    from dataclasses import make_dataclass
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from xlerobot_interfaces.action import ArmTrajectory
    from action_msgs.msg import GoalStatus
    from xlerobot_bridge.kinematics import ServoMap
    config_dir = Path(__file__).parents[1]/'config'
    config = yaml.safe_load((config_dir/'autonomy.yaml').read_text())
    config['trajectory'] = {'commissioned':True}
    file = tmp_path/'tasks.yaml'; file.write_text(yaml.safe_dump(config))
    b = FakeBackend()
    Cal = make_dataclass('Cal', ['range_min','range_max'])
    b._calibration = {n:Cal(0,4095) for n in JOINTS}
    servo = ServoMap({n:{'range_min':0,'range_max':4095} for n in JOINTS})
    rclpy.init(args=[])
    bridge = client_node = executor = None
    try:
        bridge = TaskBridgeNode(Controller(b, Limits(), writable=True), config_dir/'sunnyxlerobot.yaml', 'real', file)
        client_node = Node('trajectory_test_client')
        executor = SingleThreadedExecutor(); executor.add_node(bridge); executor.add_node(client_node)
        client = ActionClient(client_node, ArmTrajectory, '/xlerobot/arm_trajectory')
        assert client.wait_for_server(timeout_sec=5.)
        for cancel in (False, True):
            session = bridge.controller.enable()
            goal = ArmTrajectory.Goal(session_id=session, request_id='cancel' if cancel else 'complete', arm='right',
                positions_native_rad_flat=[float(servo.native_radians(n,1.)) for n in RIGHT], times_sec=[1.])
            sent = client.send_goal_async(goal)
            executor.spin_until_future_complete(sent, timeout_sec=3.)
            handle = sent.result(); assert handle.accepted
            result = handle.get_result_async()
            if cancel:
                cancelled = handle.cancel_goal_async()
                executor.spin_until_future_complete(cancelled, timeout_sec=3.)
                assert cancelled.result().goals_canceling
            executor.spin_until_future_complete(result, timeout_sec=4.)
            assert result.done()
            if cancel:
                assert result.result().status == GoalStatus.STATUS_CANCELED
                assert not result.result().result.success
            else:
                assert result.result().result.success
                assert len(result.result().result.final_native_rad) == 6
            assert bridge.controller.mode == 'disabled'
    finally:
        if executor: executor.shutdown()
        if client_node: client_node.destroy_node()
        if bridge: bridge.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('place_verified', [True, False])
def test_delivery_runs_locally_and_requires_placement_evidence(place_verified):
    import asyncio
    from xlerobot_bridge.delivery import DeliveryNode
    calls = []
    def ready(value):
        f = Future(); f.set_result(value); return f
    def child(kind):
        def send(goal):
            calls.append(kind)
            return ready(NS(accepted=True, get_result_async=lambda: ready(NS(status=4,
                result=NS(success=True, placed_verified=place_verified, message='done')))))
        return NS(server_is_ready=lambda:True, send_goal_async=send)
    r = recipe(); r['tray_on_robot'] = True
    config = dict(grasping={'recipes': {'orange':r}}, navigation={
        'waypoints':{'table':{},'delivery':{}}, 'travel_pose':r['start_pose'], 'pose_tolerance':1.})
    async def wait(future, handle, timeout): return future.result()
    async def verify(handle): calls.append('verify_arrival')
    node = NS(config=config, current=None, busy=True, wait=wait, verify_tray=verify,
        enable=NS(call_async=lambda _:ready(NS(success=True,message='{"session_id":"test"}'))),
        stop=NS(call_async=lambda _:ready(NS(success=True))),
        clients={'navigate':child('navigate'), 'grasp':child('grasp')})
    terminal = []
    handle = NS(request=NS(recipe='orange', source_waypoint='table', delivery_waypoint='delivery'),
        is_cancel_requested=False,publish_feedback=lambda _:None,
        succeed=lambda:terminal.append('success'), abort=lambda:terminal.append('failed'))
    result = asyncio.run(DeliveryNode.execute(node,handle))
    assert result.success is place_verified
    assert calls == (['navigate','grasp','navigate','verify_arrival'] if place_verified else ['navigate','grasp'])
    assert terminal == (['success'] if place_verified else ['failed'])
    assert node.busy is False
