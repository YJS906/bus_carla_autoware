#!/usr/bin/env python3
"""Read-only audit of the installed UE4 cooked Rosa assets and saved measurements.

Does not infer a physical vehicle size from a planning parameter or rewrite assets.
The package reader deliberately accepts only the installed UE4 cooked layout.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct

from inspect_fusorosa_physics_asset import inspect


def cooked_package(path):
    data = path.read_bytes()
    payload = path.with_suffix('.uexp').read_bytes()
    if struct.unpack_from('<Ii', data) != (0x9E2A83C1, -7):
        raise ValueError('Unsupported cooked package version: ' + str(path))
    header = struct.unpack_from('<i', data, 24)[0]
    count, cursor = struct.unpack_from('<ii', data, 41)
    export_count, export_offset = struct.unpack_from('<ii', data, 57)
    if header != len(data) or not 0 < count < 10000 or not 0 < export_count < 10000:
        raise ValueError('Unexpected package summary: ' + str(path))
    names = []
    for _ in range(count):
        size = struct.unpack_from('<i', data, cursor)[0]
        cursor += 4
        if not 0 < size < 4096:
            raise ValueError('Unsupported name encoding')
        names.append(data[cursor:cursor + size - 1].decode())
        cursor += size + 4
    exports = []
    for index in range(export_count):
        offset = export_offset + index * 104
        name_index = struct.unpack_from('<i', data, offset + 16)[0]
        size, absolute = struct.unpack_from('<qq', data, offset + 28)
        start = absolute - header
        if not 0 <= name_index < len(names) or start < 0 or start + size > len(payload):
            raise ValueError('Unexpected export extent')
        exports.append((names[name_index], start, payload[start:start + size]))
    return data, payload, names, exports


def blueprint_properties(path):
    data, payload, names, exports = cooked_package(path)
    result = {'path': str(path), 'sha256': hashlib.sha256(data).hexdigest(),
              'uexp_sha256': hashlib.sha256(payload).hexdigest(), 'components': []}
    for export, start, raw in exports:
        properties = []
        # Scan only fully tagged, typed values. This is an inspector, not a
        # general deserializer; absence is not proof of an inherited default.
        for i in range(max(0, len(raw) - 28)):
            ni, number, ti, type_number, size, array = struct.unpack_from('<6i', raw, i)
            if not (0 <= ni < len(names) and 0 <= ti < len(names)
                    and number == type_number == array == 0):
                continue
            name, kind = names[ni], names[ti]
            value = None
            if kind == 'FloatProperty' and size == 4 and raw[i + 24] == 0:
                value = struct.unpack_from('<f', raw, i + 25)[0]
            elif kind == 'StructProperty' and size == 12 and i + 61 <= len(raw):
                subtype = struct.unpack_from('<i', raw, i + 24)[0]
                if (0 <= subtype < len(names) and names[subtype] in ('Vector', 'Rotator')
                        and raw[i + 48] == 0):
                    value = list(struct.unpack_from('<3f', raw, i + 49))
            if value is not None:
                properties.append({'name': name, 'value': value,
                                   'uexp_tag_offset': start + i})
        if properties:
            result['components'].append({'export': export, 'properties': properties})
    return result


def audit(root, carla_root):
    asset_root = carla_root / 'CarlaUE4/Content/Carla'
    blueprint_root = asset_root / 'Blueprints/Vehicles/MitsubishiFusoRosa'
    physics = inspect(asset_root / 'Static/Bus/Mitsubishi_FusoRosa/Phys_FusoRosa.uasset')
    old_geometry = json.loads((root / 'docs/validation/carla-bus-route-20261022/bus-geometry.json').read_text())
    old_asset = json.loads((root / 'docs/validation/carla-bus-envelope-20261022/physics-asset.json').read_text())
    old_contact = json.loads((root / 'docs/validation/carla-bus-envelope-20261022/summary.json').read_text())
    return {
        'scope': 'Installed assets read now; physical dimensions/contact measurements are historical 2026-10-22, not a new drive.',
        'blueprints': [blueprint_properties(p) for p in sorted(blueprint_root.glob('*.uasset'))],
        'physics_asset': physics,
        'physics_asset_matches_measured_baseline': all(physics[k] == old_asset[k] for k in ('sha256', 'uexp_sha256')),
        'recorded_mesh_bbox_dimensions_m': [2 * x for x in old_geometry['bounding_box']['extent']],
        'recorded_body_contact_width_m': old_contact['body_width_m'],
        'recorded_front_wheel_contact_width_m': old_contact['front_wheel_contact_width_m'],
        'reference_specification': {
            'source': 'https://fuso.com.ph/wp-content/uploads/2019/06/Rosa-1.pdf',
            'body_width_m': 2.010, 'height_m': 2.630,
            'variants_length_wheelbase_m': [[6.245, 3.490], [6.990, 3.995], [7.730, 4.550]],
            'limitation': 'Reference Rosa brochure; exact generation/variant of CARLA mesh not yet established. Body width does not include arbitrary wheel spheres or necessarily mirrors.'
        },
        'runtime_api': {'scale_supported': False,
                        'evidence': 'Installed carla.Vehicle exposes no set_scale or mesh/bone mutation; carla.Transform contains location/rotation.'},
        'editor_present_in_installation': any((carla_root / p).exists() for p in (
            'Engine/Binaries/Linux/UE4Editor', 'Engine/Binaries/Linux/UnrealEditor')),
        'installed_build': 'Packaged CarlaUE4-Linux-Shipping, cooked assets; not an editable/cookable Unreal source project.',
        'normalization_status': 'Not applied. Need editable mesh/physics/wheel assets and compatible UE4 cook pipeline or a fully validated replacement bus.',
        'safety': 'No planning envelope, collision settings, safety thresholds, physical shapes or mesh modified.'
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--carla-root', type=Path, default=Path('/home/a/CARLA/0.9.16'))
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = audit(Path(__file__).resolve().parents[1], args.carla_root)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({k: result[k] for k in ('physics_asset_matches_measured_baseline',
          'editor_present_in_installation', 'normalization_status')}))
