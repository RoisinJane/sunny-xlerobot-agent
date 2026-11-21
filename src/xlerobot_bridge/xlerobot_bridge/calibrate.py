"""Offline measurement validation and IK path compilation; never opens hardware."""
import argparse
import hashlib
import json
from pathlib import Path
import yaml
import numpy as np
from .kinematics import MeasuredArm, ServoMap
from .handeye import solve_eye_to_hand, validate_eye_to_hand, board_pose
from .autonomy import JointPath
from .control import Limits


def read(path):
    return yaml.safe_load(Path(path).read_text())


def compile_path(arm, start, waypoints, limits):
    names = arm.names + (arm.names[0].replace('shoulder_pan', 'gripper'),)
    current = dict(start)
    points, times = [], []
    for waypoint in waypoints:
        q = arm.q_from_normalized(current)
        solved = arm.inverse(waypoint['tcp_xyz_m'], q, tool_axis=waypoint.get('tool_axis'))
        solved[names[-1]] = float(waypoint['gripper_normalized'])
        points.append([float(solved[n]) for n in names])
        times.append(float(waypoint['time_sec']))
        current.update(solved)
    path = JointPath(start, names, points, times, limits)
    # Preserve samples for independent swept-volume/collision review. FK alone
    # cannot certify elbow/table or inter-arm clearance.
    sampled = []
    for t in np.linspace(0, path.duration, int(path.duration/.05)+2):
        target = path.sample(float(t))
        sampled.append({'time_sec': float(t), 'tcp_xyz_m': arm.forward(arm.q_from_normalized(target))[:3,3].tolist()})
    return {'names': list(names), 'points': points, 'times_sec': times,
            'tcp_samples': sampled, 'commissioned': False,
            'requires': ['physical swept-volume collision review', 'gripper contact/release trial']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=['validate-arm', 'solve-handeye', 'compile-path', 'board-pose'])
    parser.add_argument('--input', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--robot-config')
    parser.add_argument('--geometry')
    args = parser.parse_args()
    data = read(args.input)
    if args.operation == 'board-pose':
        import cv2
        image = cv2.imread(data['image_path'])
        if image is None:
            raise ValueError('Cannot read calibration image')
        result = board_pose(image, data['camera_matrix'], data['distortion'],
                            data['columns'], data['rows'], data['square_m'])
        result['camera_frame_id'] = data['camera_frame_id']
    elif args.operation == 'solve-handeye':
        result = solve_eye_to_hand(data['training_samples'])
        result['validation'] = validate_eye_to_hand(result, data['validation_samples'])
    else:
        config = read(args.robot_config)
        servo = ServoMap.load(config['calibration_path'], config['calibration_sha256'])
        geometry = read(args.geometry)
        arm = MeasuredArm(geometry, servo)
        if args.operation == 'validate-arm':
            result = arm.validate_measurements(data['validation_samples'])
        else:
            report = arm.validate_measurements(geometry['validation_samples'])
            if not report['passed']:
                raise ValueError('Independent arm geometry validation failed')
            result = compile_path(arm, data['start_pose'], data['waypoints'], Limits(**config['limits']))
        result['geometry_sha256'] = hashlib.sha256(Path(args.geometry).read_bytes()).hexdigest()
        result['calibration_sha256'] = config['calibration_sha256']
    result['input_sha256'] = hashlib.sha256(Path(args.input).read_bytes()).hexdigest()
    # Never overwrite calibration files or a previously reviewed artifact.
    with Path(args.output).open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')

if __name__ == '__main__':
    main()
