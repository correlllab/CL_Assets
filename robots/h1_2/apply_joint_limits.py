#!/usr/bin/env python3
"""Write the H1-2's measured joint stops (joint_limits.yaml) into every H1-2 URDF and MJCF.

Usage: python robots/h1_2/apply_joint_limits.py [--check]

Rewrites, in place and nothing else, each body joint's <limit lower upper> in the URDFs and
its range="low high" in the hand-written MJCFs listed below, then reruns
robosuite_assets/build_assets.py, which derives robosuite_assets/ from
mujoco_assets/h1_2_magpie.xml. With --check it writes nothing and exits 1, naming each file
and joint whose limits differ from joint_limits.yaml. Velocity and effort limits are left
as they are. Needs PyYAML (and mujoco, for build_assets.py).
"""

import argparse
import os
import re
import subprocess
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CL_ASSETS = os.path.normpath(os.path.join(HERE, '..', '..'))
TABLE = os.path.join(HERE, 'joint_limits.yaml')

# The hand-written H1-2 models; robosuite_assets/robots/h1_2/robot.xml is build_assets.py's
URDFS = [
    'ros_assets/h1_2_magpie.urdf',
    'ros_assets/h1_2_magpie_ros.urdf',
    'ros_assets/h1_2_magpie_sphere.urdf',
    'ros_assets/h1_2_magpie_homie.urdf',
    'ros_assets/h1_2_handless.urdf',
    'ros_assets/h1_2_handless_ros.urdf',
    'ros_assets/h1_2_handless_sphere.urdf',
]
MJCFS = [
    'mujoco_assets/h1_2_magpie.xml',
    'mujoco_assets/h1_2_handless.xml',
]
GENERATED_MJCFS = ['robosuite_assets/robots/h1_2/robot.xml']
BUILD_ASSETS = os.path.join(CL_ASSETS, 'robosuite_assets', 'build_assets.py')


def load_stops(path=TABLE):
    """Return {joint name: (lower stop, upper stop)} in rad from joint_limits.yaml."""
    with open(path) as handle:
        joints = yaml.safe_load(handle)['joints']
    return {name: (float(j['lower']['stop']), float(j['upper']['stop']))
            for name, j in joints.items()}


def _number(value):
    """Format a stop as the table writes it (shortest round-trip form)."""
    return repr(float(value))


def _urdf_pattern(name):
    """Match one URDF joint's <limit> lower and upper attributes, inside its own element."""
    return re.compile(
        r'(<joint\s+name="' + re.escape(name) + r'"(?:(?!</joint>).)*?<limit\b[^>]*?\blower=")'
        r'([^"]*)("[^>]*?\bupper=")([^"]*)(")', re.S)


def _mjcf_pattern(name):
    """Match one MJCF joint's range attribute (robosuite names the leg joints *_leg_*)."""
    names = {name, name.replace('left_', 'left_leg_', 1).replace('right_', 'right_leg_', 1)}
    alternatives = '|'.join(re.escape(n) for n in sorted(names))
    return re.compile(r'(<joint\b[^>]*?\bname="(?:' + alternatives + r')"[^>]*?\brange=")'
                      r'([^"]*)(")', re.S)


def _apply(text, stops, kind):
    """Return (new text, [(joint, old, new)] for each joint whose limits change).

    Raises ValueError for a joint the file does not hold exactly once.
    """
    changes = []
    for name, (low, high) in stops.items():
        if kind == 'urdf':
            pattern = _urdf_pattern(name)
            found = pattern.findall(text)
            if len(found) != 1:
                raise ValueError(f'{name}: {len(found)} <limit> elements')
            old = (float(found[0][1]), float(found[0][3]))
            text = pattern.sub(lambda m: m.group(1) + _number(low) + m.group(3)
                               + _number(high) + m.group(5), text)
        else:
            pattern = _mjcf_pattern(name)
            found = pattern.findall(text)
            if len(found) != 1:
                raise ValueError(f'{name}: {len(found)} range attributes')
            old = tuple(float(v) for v in found[0][1].split())
            text = pattern.sub(lambda m: m.group(1) + f'{_number(low)} {_number(high)}'
                               + m.group(3), text)
        if old != (low, high):
            changes.append((name, old, (low, high)))
    return text, changes


def main():
    """Apply (or with --check, verify) the table's stops in every H1-2 model file."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--check', action='store_true',
                        help='write nothing; exit 1 if any file differs from the table')
    args = parser.parse_args()
    stops = load_stops()
    files = [(f, 'urdf') for f in URDFS] + [(f, 'mjcf') for f in MJCFS]
    if args.check:
        files += [(f, 'mjcf') for f in GENERATED_MJCFS]
    stale = 0
    for rel, kind in files:
        path = os.path.join(CL_ASSETS, rel)
        with open(path) as handle:
            text = handle.read()
        try:
            new_text, changes = _apply(text, stops, kind)
        except ValueError as error:
            sys.exit(f'{rel}: {error}')
        for name, old, new in changes:
            print(f'{rel}: {name} {old} -> {new}')
        stale += len(changes)
        if changes and not args.check:
            with open(path, 'w') as handle:
                handle.write(new_text)
    if args.check:
        sys.exit(1 if stale else 0)
    # robosuite_assets/ is generated from mujoco_assets/h1_2_magpie.xml
    subprocess.run([sys.executable, BUILD_ASSETS], check=True)


if __name__ == '__main__':
    main()
