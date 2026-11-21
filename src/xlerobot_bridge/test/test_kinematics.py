"""Mathematical fixtures only; these dimensions are never installed as robot data."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from xlerobot_bridge.kinematics import ServoMap, MeasuredArm
from xlerobot_bridge.model import RIGHT, SafetyError
from xlerobot_bridge.handeye import solve_eye_to_hand, validate_eye_to_hand
from xlerobot_bridge.autonomy import JointPath
from xlerobot_bridge.control import Limits


def fixture():
    servo = ServoMap({n: {'range_min': 0, 'range_max': 4095} for n in RIGHT})
    home = np.eye(4); home[:3,3] = [.3, 0, .15]
    geometry = dict(schema_version=1, source='physical_measurement', joint_names=list(RIGHT[:5]),
        reference_raw=[2048]*5, axis_points_m=[[0,0,0],[0,0,.1],[.1,0,.1],[.2,0,.1],[.3,0,.15]],
        positive_axis_directions=[[0,0,1],[0,1,0],[0,1,0],[0,1,0],[1,0,0]],
        T_arm_tcp_reference=home.tolist(), frame_id='test_fixture')
    return MeasuredArm(geometry, servo)


def test_native_mapping_uses_4096_and_no_double_offset():
    s = ServoMap({RIGHT[0]: {'range_min': 1026, 'range_max': 3403, 'homing_offset': -127}})
    raw = s.to_raw(RIGHT[0], -96.8)
    assert s.native_radians(RIGHT[0], -96.8) == pytest.approx((raw-(1026+3403)/2)*2*np.pi/4096)
    assert s.from_native_radians(RIGHT[0], s.native_radians(RIGHT[0], -96.8)) == pytest.approx(-96.8)
    with pytest.raises(SafetyError): s.from_native_radians(RIGHT[0], 100)


def test_fk_rotation_about_measured_axis():
    arm = fixture()
    assert arm.forward([0]*5)[:3,3] == pytest.approx([.3,0,.15])
    assert arm.forward([np.pi/2,0,0,0,0])[:3,3] == pytest.approx([0,.3,.15])


def test_quantized_ik_reachable_and_unreachable():
    arm = fixture()
    target = arm.forward([.1,.15,-.1,.05,0])[:3,3]
    command = arm.inverse(target, np.array([.05,.1,-.05,.02,0]))
    actual = arm.forward(arm.q_from_normalized(command))[:3,3]
    assert np.linalg.norm(actual-target) < .002
    with pytest.raises(SafetyError): arm.inverse([10,0,0], np.zeros(5))


def test_validation_rejects_self_reference_and_duplicate():
    arm = fixture()
    with pytest.raises(SafetyError):
        arm.validate_measurements([dict(raw=[2048]*5, tcp_xyz_m=[.3,0,.15])]*2)
    with pytest.raises(SafetyError): arm.validate_measurements([], tolerance_m=float('inf'))


def pairs(count=12):
    rng = np.random.default_rng(321)
    def pose():
        t = np.eye(4); t[:3,:3] = Rotation.from_rotvec(rng.normal(size=3)*.3).as_matrix()
        t[:3,3] = rng.normal(size=3)*.1
        return t
    camera, target = pose(), pose()
    samples = []
    for _ in range(count):
        gripper = pose()
        samples.append(dict(T_base_gripper=gripper.tolist(),
                            T_camera_target=(np.linalg.inv(camera)@gripper@target).tolist()))
    return camera, target, samples


def test_handeye_recovers_both_unknown_transforms():
    camera, target, samples = pairs()
    solution = solve_eye_to_hand(samples[:10])
    assert solution['T_base_camera'] == pytest.approx(camera, abs=1e-6)
    assert solution['T_gripper_target'] == pytest.approx(target, abs=1e-6)
    assert validate_eye_to_hand(solution, samples[10:])['passed']
    samples[10]['T_camera_target'][0][3] += .05
    assert not validate_eye_to_hand(solution, samples[10:])['passed']


def test_handeye_rejects_unobservable_motion():
    _,_,samples = pairs()
    with pytest.raises(SafetyError): solve_eye_to_hand([samples[0]]*8)


def test_quintic_speed_limit_is_peak_speed_not_average():
    names = list(RIGHT)
    start = dict.fromkeys(names, 0.)
    with pytest.raises(SafetyError): JointPath(start, names, [[5.]*6], [1.], Limits())
    path = JointPath(start, names, [[5.]*6], [2.], Limits())
    assert path.sample(1.)[names[0]] == pytest.approx(2.5)
    assert path.sample(.001)[names[0]] < 1e-7
    times = np.linspace(0, 2, 1001)
    speed = np.diff([path.sample(t)[names[0]] for t in times])/.002
    assert max(speed) <= 5.
