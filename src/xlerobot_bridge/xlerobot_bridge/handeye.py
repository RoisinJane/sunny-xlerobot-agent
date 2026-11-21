"""Offline eye-to-hand calibration for a locked head camera and wrist target.

Solve T_base_camera * T_camera_target = T_base_gripper * T_gripper_target.
No motors or cameras are opened. Fitted residuals are not physical validation.
"""
import hashlib
import json
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from .kinematics import transform
from .model import SafetyError


def unpack(x):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_rotvec(x[:3]).as_matrix()
    t[:3, 3] = x[3:]
    return t


def fingerprint(sample):
    return hashlib.sha256(json.dumps({k: transform(sample[k]).tolist() for k in ('T_base_gripper', 'T_camera_target')}, sort_keys=True).encode()).hexdigest()


def solve_eye_to_hand(samples):
    if len(samples) < 8:
        raise SafetyError('Need at least 8 synchronized gripper/target pose pairs')
    if len({fingerprint(s) for s in samples}) != len(samples):
        raise SafetyError('Training poses must be distinct')
    gs = [transform(s['T_base_gripper']) for s in samples]
    cs = [transform(s['T_camera_target']) for s in samples]
    rotations = np.array([Rotation.from_matrix(g[:3, :3]@gs[0][:3, :3].T).as_rotvec() for g in gs[1:]])
    singular = np.linalg.svd(rotations, compute_uv=False)
    if singular[1] < .10:
        raise SafetyError('Insufficient rotation diversity; excite at least two independent axes')
    def error(x):
        a, b = unpack(x[:6]), unpack(x[6:])
        residual = []
        for g, c in zip(gs, cs):
            left, right = a@c, g@b
            residual.extend(left[:3, 3]-right[:3, 3])
            residual.extend(.1*Rotation.from_matrix(left[:3, :3]@right[:3, :3].T).as_rotvec())
        return residual
    fit = least_squares(error, np.zeros(12), max_nfev=1500, ftol=1e-11, xtol=1e-11, gtol=1e-11)
    if not fit.success or np.linalg.matrix_rank(fit.jac, tol=1e-7) < 12:
        raise SafetyError('Unobservable or failed hand-eye solution')
    a, b = unpack(fit.x[:6]), unpack(fit.x[6:])
    residuals = [float(np.linalg.norm((a@c)[:3, 3]-(g@b)[:3, 3])) for g,c in zip(gs,cs)]
    angular = [float(np.linalg.norm(Rotation.from_matrix((a@c)[:3,:3]@(g@b)[:3,:3].T).as_rotvec())) for g,c in zip(gs,cs)]
    if max(angular) > np.deg2rad(2):
        raise SafetyError('Hand-eye angular residual exceeds 2 degrees')
    if max(residuals) > .01:
        raise SafetyError('Hand-eye training residual exceeds 10 mm')
    return {'training_fingerprints': [fingerprint(s) for s in samples],
            'max_fit_rotation_rad': max(angular), 'T_base_camera': a.tolist(), 'T_gripper_target': b.tolist(),
            'max_fit_residual_m': max(residuals), 'independent_validation_required': True,
            'camera_constraint': 'head fixed at the capture pose'}


def validate_eye_to_hand(solution, independent_samples, tolerance_m=.005):
    if not 0 < tolerance_m <= .005:
        raise SafetyError('Validation tolerance must be positive and <=5 mm')
    fingerprints = [fingerprint(s) for s in independent_samples]
    if len(set(fingerprints)) != len(fingerprints) or set(fingerprints) & set(solution.get('training_fingerprints', [])):
        raise SafetyError('Validation samples must be distinct and held out')
    if len(independent_samples) < 2:
        raise SafetyError('Need independent held-out samples')
    a, b = transform(solution['T_base_camera']), transform(solution['T_gripper_target'])
    errors = [float(np.linalg.norm((a@transform(s['T_camera_target']))[:3, 3]-
                                  (transform(s['T_base_gripper'])@b)[:3, 3]))
              for s in independent_samples]
    angular = [float(np.linalg.norm(Rotation.from_matrix((a@transform(s['T_camera_target']))[:3,:3] @
                (transform(s['T_base_gripper'])@b)[:3,:3].T).as_rotvec())) for s in independent_samples]
    return {'errors_m': errors, 'rotation_errors_rad': angular,
            'passed': max(errors) <= tolerance_m and max(angular) <= np.deg2rad(2)}


def board_pose(image, camera_matrix, distortion, columns, rows, square_m):
    """Metric checkerboard target pose from an offline RGB image (inner corners)."""
    import cv2
    from .kinematics import array
    if type(columns) is not int or type(rows) is not int or min(columns, rows) < 3:
        raise SafetyError('Checkerboard needs at least 3x3 inner corners')
    if not .002 <= square_m <= .1:
        raise SafetyError('Measured checker square size must be 2..100 mm')
    k = array(camera_matrix, (3,3), 'camera matrix')
    if k[0,0] <= 0 or k[1,1] <= 0 or not np.allclose(k[2], [0,0,1]):
        raise SafetyError('Invalid camera intrinsics')
    d = np.asarray(distortion, dtype=float)
    if d.ndim != 1 or len(d) not in (4,5,8,12,14) or not np.isfinite(d).all():
        raise SafetyError('Invalid OpenCV distortion coefficients')
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCornersSB(gray, (columns,rows))
    if not found:
        raise SafetyError('Complete checkerboard not found')
    points = np.zeros((columns*rows,3), dtype=np.float64)
    points[:,:2] = np.mgrid[0:columns,0:rows].T.reshape(-1,2)*square_m
    ok, r, t = cv2.solvePnP(points, corners, k, d)
    if not ok:
        raise SafetyError('Board PnP failed')
    rotation = cv2.Rodrigues(r)[0]
    if np.min((rotation@points.T+t)[2]) <= 0:
        raise SafetyError('Board solution behind camera')
    projected = cv2.projectPoints(points,r,t,k,d)[0]
    residual = float(np.max(np.linalg.norm(projected.reshape(-1,2)-corners.reshape(-1,2),axis=1)))
    if residual > 1.:
        raise SafetyError('Board reprojection error exceeds 1 pixel')
    pose = np.eye(4); pose[:3,:3] = rotation; pose[:3,3] = t[:,0]
    return {'T_camera_target': pose.tolist(), 'max_reprojection_error_px': residual,
            'target_origin': 'first detected inner corner; preserve board indexing across samples'}
