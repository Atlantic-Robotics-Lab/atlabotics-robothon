"""Loading and checking of localization profiles (config/profiles/<name>.yaml)."""
import os

import yaml

_REQUIRED_TOP = ('profile', 'frames', 'detection', 'board', 'detected_frames', 'offset_frames')


def _search_dirs():
    dirs = []
    try:
        from ament_index_python.packages import get_package_share_directory
        dirs.append(os.path.join(get_package_share_directory('perception_system'), 'config', 'profiles'))
    except Exception:  # not installed (e.g. running tests from the source tree)
        pass
    # source tree: perception_system/perception_system/board_profile.py -> perception_system/config/profiles
    dirs.append(os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'config', 'profiles'))
    return dirs


def resolve_profile_path(name_or_path):
    """A path to a .yaml file, or the name of a profile in config/profiles."""
    if name_or_path.endswith(('.yaml', '.yml')) or os.sep in name_or_path:
        if os.path.isfile(name_or_path):
            return name_or_path
        raise FileNotFoundError(f"Profile file not found: {name_or_path}")
    for d in _search_dirs():
        candidate = os.path.join(d, name_or_path + '.yaml')
        if os.path.isfile(candidate):
            return candidate
    raise FileNotFoundError(f"Profile '{name_or_path}' not found in: {_search_dirs()}")


def validate_profile(p, source='profile'):
    missing = [k for k in _REQUIRED_TOP if k not in p]
    if missing:
        raise ValueError(f"{source}: missing sections {missing}")
    classes = set(p['detection']['classes'])
    for key in ('required',):
        bad = [c for c in p['detection'][key] if c not in classes]
        if bad:
            raise ValueError(f"{source}: detection.{key} has classes not in detection.classes: {bad}")
    b = p['board']
    for key in ('origin_anchor', 'axis_anchor'):
        if b[key] not in classes:
            raise ValueError(f"{source}: board.{key} '{b[key]}' not in detection.classes")
    for f in p['detected_frames']:
        if f['name'] not in classes:
            raise ValueError(f"{source}: detected_frames '{f['name']}' not in detection.classes")
    anchor = p['offset_frames']['anchor']
    if anchor not in classes:
        raise ValueError(f"{source}: offset_frames.anchor '{anchor}' not in detection.classes")
    for f in p['offset_frames']['frames']:
        if len(f['offset']) != 3:
            raise ValueError(f"{source}: offset of frame '{f['name']}' must have 3 values")
        if f.get('z_from') and f['z_from'] not in classes:
            raise ValueError(f"{source}: z_from '{f['z_from']}' of frame '{f['name']}' not in detection.classes")
        if f.get('orientation', 'board') not in ('board', 'stylus', 'align'):
            raise ValueError(f"{source}: unknown orientation for frame '{f['name']}'")
    for f in p.get('fixed_frames', []):
        if f.get('parent') not in ('base', 'camera'):
            raise ValueError(f"{source}: fixed frame '{f['name']}' parent must be base or camera")


def load_profile(name_or_path='taskboard'):
    path = resolve_profile_path(name_or_path)
    with open(path) as fh:
        profile = yaml.safe_load(fh)
    validate_profile(profile, source=path)
    profile['_path'] = path
    return profile
