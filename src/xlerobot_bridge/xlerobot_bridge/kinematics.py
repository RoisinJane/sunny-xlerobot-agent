"""Measured five-axis product-of-exponentials model; no default robot geometry.

All transforms T_A_B map B coordinates into A. Native encoder increments use
4096 counts/revolution; homing offsets are already applied by the motor.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .model import LEFT, RIGHT, SafetyError


def array(value, shape, name):
    try:
        result = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise SafetyError(f'Invalid {name}') from exc
    if result.shape != shape or not np.isfinite(result).all():
        raise SafetyError(f'{name} must be finite with shape {shape}')
    return result


def transform(value, name='transform'):
    t = array(value, (4, 4), name)
    if (not np.allclose(t[3], [0, 0, 0, 1], atol=1e-8)
            or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(t[:3, :3]), 1., atol=1e-6)):
        raise SafetyError(f'{name} must be a rigid right-handed transform')
    return t


class ServoMap:
    def __init__(self, data):
        self.data = data

    @classmethod
    def load(cls, path, expected_hash):
        content = Path(path).read_bytes()
        if hashlib.sha256(content).hexdigest() != expected_hash:
            raise SafetyError('Calibration SHA256 mismatch')
        return cls(json.loads(content))

    def bounds(self, name):
        c = self.data[name]
        a, b = c['range_min'], c['range_max']
        if not (type(a) is int and type(b) is int and 0 <= a < b <= 4095):
            raise SafetyError('Invalid encoder calibration range')
        return a, b

    def to_raw(self, name, normalized):
        a, b = self.bounds(name)
        x = float(normalized)
        if not np.isfinite(x):
            raise SafetyError('Nonfinite normalized feedback')
        fraction = x / 100 if name.endswith('gripper') else (x + 100) / 200
        return a + fraction * (b-a)

    def to_normalized(self, name, raw):
        a, b = self.bounds(name)
        fraction = (float(raw)-a)/(b-a)
        return fraction*100 if name.endswith('gripper') else fraction*200-100

    def native_radians(self, name, normalized):
        a, b = self.bounds(name)
        return (self.to_raw(name, normalized) - (a+b)/2) * (2*np.pi/4096)

    def from_native_radians(self, name, radians):
        a, b = self.bounds(name)
        value = float(radians)
        if not np.isfinite(value):
            raise SafetyError('Nonfinite native angle')
        raw = (a+b)/2 + value*4096/(2*np.pi)
        if not a-1e-8 <= raw <= b+1e-8:
            raise SafetyError(f'Native angle outside calibration: {name}')
        return self.to_normalized(name, min(b, max(a, raw)))


class MeasuredArm:
    def __init__(self, geometry, servo_map):
        if geometry.get('schema_version') != 1 or geometry.get('source') != 'physical_measurement':
            raise SafetyError('Physical measurement geometry schema required')
        self.names = tuple(geometry['joint_names'])
        if self.names not in (LEFT[:5], RIGHT[:5]):
            raise SafetyError('Measured arm needs the five ordered physical joints')
        self.servo_map = servo_map
        self.reference = array(geometry['reference_raw'], (5,), 'reference_raw')
        self.origins = array(geometry['axis_points_m'], (5, 3), 'axis_points_m')
        self.axes = array(geometry['positive_axis_directions'], (5, 3), 'positive_axis_directions')
        if not np.allclose(np.linalg.norm(self.axes, axis=1), 1., atol=1e-5):
            raise SafetyError('Measured positive axis directions must be unit vectors')
        self.home = transform(geometry['T_arm_tcp_reference'])
        self.frame = geometry['frame_id']
        if not isinstance(self.frame, str) or not self.frame:
            raise SafetyError('Measured arm frame required')
        bounds = np.array([servo_map.bounds(n) for n in self.names])
        if not ((self.reference >= bounds[:, 0]) & (self.reference <= bounds[:, 1])).all():
            raise SafetyError('Reference raw must be inside saved calibration')
        self.lower = (bounds[:, 0]-self.reference)*2*np.pi/4096
        self.upper = (bounds[:, 1]-self.reference)*2*np.pi/4096

    def q_from_normalized(self, values):
        raw = np.array([self.servo_map.to_raw(n, values[n]) for n in self.names])
        return (raw-self.reference)*2*np.pi/4096

    def forward(self, q):
        q = array(q, (5,), 'joint radians relative to measured reference')
        t = np.eye(4)
        for angle, axis, point in zip(q, self.axes, self.origins):
            r = Rotation.from_rotvec(axis*angle).as_matrix()
            step = np.eye(4)
            step[:3, :3] = r
            step[:3, 3] = point-r@point
            t = t@step
        return t@self.home

    def inverse(self, xyz, seed, *, tool_axis=None, tolerance_m=.002):
        xyz = array(xyz, (3,), 'TCP target')
        seed = array(seed, (5,), 'IK seed')
        if not (0 < tolerance_m <= .005):
            raise SafetyError('IK tolerance must be positive and <=5 mm')
        if np.any(seed < self.lower) or np.any(seed > self.upper):
            raise SafetyError('IK seed outside calibration')
        direction = None if tool_axis is None else array(tool_axis, (3,), 'tool axis')
        if direction is not None and not np.isclose(np.linalg.norm(direction), 1.):
            raise SafetyError('Tool direction must be a unit vector')
        def error(q):
            t = self.forward(q)
            parts = [t[:3, 3]-xyz]
            if direction is not None:
                parts.append(.1*(t[:3, 2]-direction))
            return np.concatenate(parts)
        result = least_squares(error, seed, bounds=(self.lower, self.upper), max_nfev=250,
                               ftol=1e-10, xtol=1e-10, gtol=1e-10)
        # Validate actual integer command quantization, not just solver convergence.
        raw = np.rint(self.reference+result.x*4096/(2*np.pi))
        q = (raw-self.reference)*2*np.pi/4096
        actual = self.forward(q)
        if (not result.success or np.linalg.norm(actual[:3, 3]-xyz) > tolerance_m
                or np.any(q < self.lower-1e-9) or np.any(q > self.upper+1e-9)
                or (direction is not None and np.dot(actual[:3, 2], direction) < np.cos(np.deg2rad(2)))):
            raise SafetyError('No quantized IK solution within position/tool-axis tolerance')
        return {n: self.servo_map.to_normalized(n, r) for n, r in zip(self.names, raw)}

    def validate_measurements(self, samples, tolerance_m=.005):
        if not 0 < tolerance_m <= .005:
            raise SafetyError('Validation tolerance must be positive and <=5 mm')
        if len(samples) < 2:
            raise SafetyError('At least two independent non-reference TCP measurements required')
        errors = []
        poses = []
        for sample in samples:
            raw = array(sample['raw'], (5,), 'validation raw')
            if np.allclose(raw, self.reference):
                raise SafetyError('Reference pose cannot serve as independent validation')
            poses.append(raw)
            q = (raw-self.reference)*2*np.pi/4096
            if np.any(q < self.lower) or np.any(q > self.upper):
                raise SafetyError('Validation pose outside calibration')
            expected = array(sample['tcp_xyz_m'], (3,), 'independently measured TCP')
            errors.append(float(np.linalg.norm(self.forward(q)[:3, 3]-expected)))
        if len({tuple(p) for p in poses}) != len(poses):
            raise SafetyError('Duplicate validation poses')
        return {'max_error_m': max(errors), 'errors_m': errors,
                'passed': max(errors) <= tolerance_m, 'scope': 'measured local poses only'}
