"""Validate local autonomy configuration; missing measurements stay unavailable."""
from pathlib import Path
import math
import yaml

from .autonomy import validate_pose, vector
from .control import finite
from .model import JOINTS, LEFT, RIGHT, SafetyError


def load_tasks(path, limits):
    data = yaml.safe_load(Path(path).read_text())
    if not isinstance(data, dict) or set(data) not in ({'schema_version', 'navigation', 'grasping', 'perception'}, {'schema_version', 'navigation', 'grasping', 'perception', 'trajectory'}):
        raise SafetyError('Invalid autonomy config sections')
    if data['schema_version'] != 1:
        raise SafetyError('Unsupported autonomy schema')
    trajectory = data.setdefault('trajectory', {'commissioned': False})
    if set(trajectory) != {'commissioned'} or type(trajectory['commissioned']) is not bool:
        raise SafetyError('Invalid trajectory commissioning config')
    nav = data['navigation']
    for key in ('commissioned', 'geometry_verified', 'sensor_mount_verified'):
        if type(nav[key]) is not bool:
            raise SafetyError(f'{key} must be boolean')
    for key, lo, hi in (('pose_tolerance', .1, 2.), ('minimum_clearance_m', .1, 1.),
                        ('scan_timeout_sec', .1, 1.), ('max_duration_sec', 1., 300.)):
        if not lo <= finite(nav[key], key) <= hi:
            raise SafetyError(f'Invalid {key}')
    if nav['travel_pose']:
        validate_pose(nav['travel_pose'], limits, complete=True)
    radius = nav['footprint_radius_m']
    if radius is not None and not .1 <= finite(radius, 'footprint radius') <= 1.:
        raise SafetyError('Invalid measured footprint radius')
    if nav['sensor_mount_verified']:
        vector(nav['camera_mount_xyz'], 3, 'camera mount translation')
        vector(nav['camera_mount_rpy'], 3, 'camera mount orientation')
        if not nav['travel_pose']:
            raise SafetyError('Static camera transform requires a locked, taught head pose')
    if not isinstance(nav['waypoints'], dict):
        raise SafetyError('waypoints must be a mapping')
    for name, pose in nav['waypoints'].items():
        if not name or not isinstance(pose, dict) or set(pose) != {'x', 'y', 'yaw'}:
            raise SafetyError('Invalid named waypoint')
        for key in pose:
            finite(pose[key], f'{name}.{key}')
    recipes = data['grasping']['recipes']
    if not isinstance(recipes, dict):
        raise SafetyError('recipes must be a mapping')
    for name, recipe in recipes.items():
        if type(recipe['commissioned']) is not bool:
            raise SafetyError('Recipe commissioned flag must be boolean')
        names = recipe['names']
        if names not in (list(LEFT), list(RIGHT)):
            raise SafetyError('A recipe must control exactly one five-joint arm plus gripper')
        validate_pose(recipe['start_pose'], limits, complete=True)
        if not recipe['points'] or len(recipe['points']) != len(recipe['times_sec']):
            raise SafetyError('Recipe requires points and times')
        # Fully check speed and bounds, including the transition from its taught start.
        from .autonomy import JointPath
        JointPath(recipe['start_pose'], names, recipe['points'], recipe['times_sec'], limits)
        for key in ('object_before_m', 'object_after_m'):
            vector(recipe[key], 3, key)
        tolerance = finite(recipe['object_tolerance_m'], 'object tolerance')
        if not .005 <= tolerance <= .05:
            raise SafetyError('Object verification tolerance must be 0.005..0.05 m')
        if math.dist(recipe['object_before_m'], recipe['object_after_m']) <= 2 * tolerance:
            raise SafetyError('Pre/post object volumes must be disjoint to verify pickup')
        if recipe['object_after_m'][2] - recipe['object_before_m'][2] < .03:
            raise SafetyError('Fixed pickup must lift the observed object at least 0.03 m')
        place_keys = {'place_points', 'place_times_sec', 'object_placed_m'}
        if place_keys & set(recipe):
            if not place_keys <= set(recipe):
                raise SafetyError('Pick-place needs all place trajectory and verification fields')
            place_start = dict(recipe['start_pose'])
            place_start.update(dict(zip(names, recipe['points'][-1])))
            JointPath(place_start, names, recipe['place_points'], recipe['place_times_sec'], limits)
            vector(recipe['object_placed_m'], 3, 'placed object position')
            if math.dist(recipe['object_before_m'], recipe['object_placed_m']) <= 2 * recipe['object_tolerance_m']:
                raise SafetyError('Table and tray verification regions must not overlap')
        if type(recipe.get('tray_on_robot', False)) is not bool:
            raise SafetyError('tray_on_robot must be boolean')
        if 'place_points' in recipe:
            if math.dist(recipe['object_after_m'], recipe['object_placed_m']) <= 2*tolerance:
                raise SafetyError('Held and placed verification regions must be disjoint')
            # The final observation follows opening and withdrawal; a closed gripper
            # sitting in the tray does not prove release.
            if recipe['place_points'][-1][-1] < recipe['start_pose'][names[-1]]:
                raise SafetyError('Final gripper must be at least as open as the recorded start')
        if not isinstance(recipe['label'], str) or not recipe['label']:
            raise SafetyError('Object label required')
    return data
