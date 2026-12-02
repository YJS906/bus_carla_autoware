"""Identify deployed planner libraries from the running processes in their container."""
import hashlib
import json
import os
from pathlib import Path

MODULES = {
    'libautoware_behavior_path_planner_common.so',
    'libautoware_behavior_path_lane_change_module.so',
    'libsmoother.so',
    'libautoware_behavior_velocity_crosswalk_module.so',
    'libautoware_motion_velocity_dynamic_obstacle_stop_module.so',
    'libautoware_motion_velocity_out_of_lane_module.so',
    'libautoware_behavior_velocity_intersection_module.so',
    'libautoware_path_optimizer.so',
}


def loaded_modules():
    mappings = set()
    for maps in Path('/proc').glob('[0-9]*/maps'):
        try:
            rows = maps.read_text().splitlines()
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        for row in rows:
            fields = row.split(maxsplit=5)
            if len(fields) == 6:
                path = Path(fields[5].removesuffix(' (deleted)'))
                if path.name in MODULES:
                    mappings.add((path, int(fields[4]), fields[3]))
    result = {}
    for path, inode, device in sorted(mappings):
        major, minor = (int(part, 16) for part in device.split(':'))
        with path.open('rb') as stream:
            stat = os.fstat(stream.fileno())
            if stat.st_ino != inode or stat.st_dev != os.makedev(major, minor):
                raise RuntimeError(f'Installed library no longer matches mapped file: {path}')
            digest = hashlib.file_digest(stream, 'sha256').hexdigest()
        result.setdefault(path.name, []).append({'path': str(path), 'sha256': digest})
    return result


if __name__ == '__main__':
    print(json.dumps(loaded_modules()))
