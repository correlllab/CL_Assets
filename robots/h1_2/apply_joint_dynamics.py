#!/usr/bin/env python3
"""Write the H1-2's measured joint dynamics (joint_dynamics.yaml) into every H1-2 MJCF.

Usage: python robots/h1_2/apply_joint_dynamics.py [--check]

Rewrites per-joint armature, damping, and frictionloss attributes on the 27 body joints in the
hand-written MJCFs (mujoco_assets/h1_2_magpie.xml, mujoco_assets/h1_2_handless.xml), updates
gravcomp on the Magpie gripper bodies (mujoco_assets/h1_2_magpie.xml, magpie_gripper.xml,
magpie_gripper_left.xml), and reruns robosuite_assets/build_assets.py so robosuite_assets/ stays
synchronized. With --check it writes nothing and exits 1, naming each file, joint, or body that
differs from joint_dynamics.yaml. Needs PyYAML (and mujoco, for build_assets.py).
"""

import argparse
import os
import re
import subprocess
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CL_ASSETS = os.path.normpath(os.path.join(HERE, '..', '..'))
TABLE = os.path.join(HERE, 'joint_dynamics.yaml')

MJCFS = [
    'mujoco_assets/h1_2_magpie.xml',
    'mujoco_assets/h1_2_handless.xml',
]
GENERATED_MJCFS = ['robosuite_assets/robots/h1_2/robot.xml']
GRIPPER_GRAVCOMP_FILES = [
    'mujoco_assets/h1_2_magpie.xml',
    'mujoco_assets/magpie_gripper.xml',
    'mujoco_assets/magpie_gripper_left.xml',
]
GENERATED_GRIPPER_FILES = [
    'robosuite_assets/robots/h1_2/robot.xml',
    'robosuite_assets/grippers/magpie_right_gripper.xml',
    'robosuite_assets/grippers/magpie_left_gripper.xml',
]
BUILD_ASSETS = os.path.join(CL_ASSETS, 'robosuite_assets', 'build_assets.py')
DYN_ATTRS = ('armature', 'damping', 'frictionloss')


def load_dynamics(path=TABLE):
    """Return (joints_dict, gravcomp_int) from joint_dynamics.yaml."""
    with open(path) as handle:
        data = yaml.safe_load(handle)
    joints = {
        name: {attr: float(j[attr]) for attr in DYN_ATTRS}
        for name, j in data['joints'].items()
    }
    gravcomp = int(data.get('gripper', {}).get('gravcomp', 0))
    return joints, gravcomp


def _number(value):
    """Format a float cleanly (shortest round-trip form)."""
    return repr(float(value))


def _joint_tag_pattern(name):
    """Match a self-closing <joint .../> tag for one body joint (including robosuite *_leg_*)."""
    names = {name, name.replace('left_', 'left_leg_', 1).replace('right_', 'right_leg_', 1)}
    alternatives = '|'.join(re.escape(n) for n in sorted(names))
    return re.compile(r'<joint\b[^>]*?\bname="(?:' + alternatives + r')"[^>]*?/>', re.S)


def _set_xml_attr(tag, attr, value_str):
    """Update or insert an attribute right before '/>' in a self-closing XML tag."""
    pat = re.compile(r'(\b' + re.escape(attr) + r'=")([^"]*)(")')
    if pat.search(tag):
        return pat.sub(lambda m: m.group(1) + value_str + m.group(3), tag, count=1)
    return tag[:-2].rstrip() + f' {attr}="{value_str}"/>'


def _get_xml_attr(tag, attr):
    m = re.search(r'\b' + re.escape(attr) + r'="([^"]*)"', tag)
    return None if m is None else float(m.group(1))


def _apply_joints(text, dynamics):
    """Return (new_text, [(joint, old_dict, new_dict)]) for joints whose dynamics differ."""
    changes = []
    for name, target in dynamics.items():
        pattern = _joint_tag_pattern(name)
        matches = list(pattern.finditer(text))
        if len(matches) != 1:
            raise ValueError(f'{name}: expected 1 <joint> tag, found {len(matches)}')
        tag = matches[0].group(0)
        old = {attr: _get_xml_attr(tag, attr) for attr in DYN_ATTRS}
        new_tag = tag
        for attr in DYN_ATTRS:
            new_tag = _set_xml_attr(new_tag, attr, _number(target[attr]))
        if old != target:
            changes.append((name, old, target))
            text = text[:matches[0].start()] + new_tag + text[matches[0].end():]
    return text, changes


def _apply_gravcomp(text, target_gravcomp):
    """Return (new_text, [(body_name, old, new)]) for every body with a gravcomp attribute."""
    changes = []
    pat = re.compile(r'<body\b[^>]*?\bgravcomp="([^"]*)"[^>]*?>', re.S)

    def _replace(match):
        tag = match.group(0)
        old_val = int(float(match.group(1)))
        if old_val == target_gravcomp:
            return tag
        name_m = re.search(r'\bname="([^"]*)"', tag)
        bname = name_m.group(1) if name_m else '<unnamed>'
        changes.append((bname, old_val, target_gravcomp))
        return re.sub(
            r'(\bgravcomp=")([^"]*)(")',
            lambda m: m.group(1) + str(target_gravcomp) + m.group(3),
            tag,
            count=1,
        )

    new_text = pat.sub(_replace, text)
    return new_text, changes


def main():
    """Apply (or with --check, verify) joint_dynamics.yaml across all H1-2 MJCFs."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        '--check', action='store_true',
        help='write nothing; exit 1 if any file differs from joint_dynamics.yaml',
    )
    args = parser.parse_args()
    dynamics, gravcomp = load_dynamics()

    joint_files = list(MJCFS) + (list(GENERATED_MJCFS) if args.check else [])
    grav_files = list(GRIPPER_GRAVCOMP_FILES) + (
        list(GENERATED_GRIPPER_FILES) if args.check else []
    )
    all_files = []
    for rel in joint_files + grav_files:
        if rel not in all_files:
            all_files.append(rel)

    stale = 0
    for rel in all_files:
        path = os.path.join(CL_ASSETS, rel)
        with open(path) as handle:
            text = handle.read()
        new_text = text
        file_changes = 0
        if rel in joint_files:
            try:
                new_text, j_changes = _apply_joints(new_text, dynamics)
            except ValueError as error:
                sys.exit(f'{rel}: {error}')
            for name, old, new in j_changes:
                print(f'{rel}: {name} {old} -> {new}')
            file_changes += len(j_changes)
        if rel in grav_files:
            new_text, g_changes = _apply_gravcomp(new_text, gravcomp)
            for bname, old, new in g_changes:
                print(f'{rel}: body {bname} gravcomp {old} -> {new}')
            file_changes += len(g_changes)
        stale += file_changes
        if file_changes and not args.check:
            with open(path, 'w') as handle:
                handle.write(new_text)

    if args.check:
        sys.exit(1 if stale else 0)
    subprocess.run([sys.executable, BUILD_ASSETS], check=True)


if __name__ == '__main__':
    main()
