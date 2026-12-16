#!/usr/bin/env python3
"""Write the H1-2's measured joint dynamics (joint_dynamics.yaml) into its MuJoCo models.

Usage: python robots/h1_2/apply_joint_dynamics.py [--check]

Sets armature, damping and frictionloss, in place and nothing else, on each of the 27 body
joints of the hand-written MJCFs listed below, by the rule and overrides in
mujoco_joint_dynamics.yaml, then reruns robosuite_assets/build_assets.py, which carries them
into robosuite_assets/robots/h1_2/robot.xml. With --check it writes nothing and exits 1, naming
each file, joint and attribute that differs from the rule. Needs PyYAML and mujoco.
"""

import argparse
import os
import re
import subprocess
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CL_ASSETS = os.path.normpath(os.path.join(HERE, '..', '..'))
TABLE = os.path.join(HERE, 'joint_dynamics.yaml')
RULE = os.path.join(HERE, 'mujoco_joint_dynamics.yaml')
# The model whose inertia the rule uses: the whole robot, grippers included
PLANT = 'mujoco_assets/h1_2_magpie.xml'
MJCFS = ['mujoco_assets/h1_2_magpie.xml', 'mujoco_assets/h1_2_handless.xml']
GENERATED_MJCFS = ['robosuite_assets/robots/h1_2/robot.xml']
BUILD_ASSETS = os.path.join(CL_ASSETS, 'robosuite_assets', 'build_assets.py')
ATTRS = ('armature', 'damping', 'frictionloss')
# the precision the MJCFs carry (decimal places)
DECIMALS = 6


def plant_inertia(armature, plant=PLANT):
    """Return {joint: I_plant} in kg m^2: PLANT's mass-matrix diagonal at q = 0 with the given armature."""
    import mujoco
    model = mujoco.MjModel.from_xml_path(os.path.join(CL_ASSETS, plant))
    dof = {name: int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)])
           for name in armature}
    for name, value in armature.items():
        model.dof_armature[dof[name]] = value
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    full = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, full, data.qM)
    return {name: float(full[a, a]) for name, a in dof.items()}


def derived_dynamics(table=TABLE, rule=RULE):
    """Return {joint: {armature, damping, frictionloss}} for the MJCFs, by the rule file's rule and overrides."""
    with open(table) as handle:
        joints = yaml.safe_load(handle)['joints']
    with open(rule) as handle:
        overrides = yaml.safe_load(handle)['overrides']
    armature = {name: float(j['armature']['value']) for name, j in joints.items()}
    inertia = plant_inertia(armature)
    out = {}
    for name, j in joints.items():
        fit, i_plant = j['coast_fit'], inertia[name]
        friction = j['frictionloss']
        values = {
            'armature': armature[name],
            'damping': max(0.0, float(fit['B'])) * i_plant,
            'frictionloss': (float(fit['A']) * i_plant if str(friction['source']).startswith('measured')
                             else float(friction['value'])),
        }
        for attr in ATTRS:
            if attr in overrides.get(name, {}):
                values[attr] = float(overrides[name][attr])
        out[name] = {attr: round(v, DECIMALS) for attr, v in values.items()}
    return out


def _joint_pattern(name):
    """Match one MJCF joint element by name (robosuite names the leg joints *_leg_*)."""
    names = {name, name.replace('left_', 'left_leg_', 1).replace('right_', 'right_leg_', 1)}
    alternatives = '|'.join(re.escape(n) for n in sorted(names))
    return re.compile(r'<joint\b[^>]*?\bname="(?:' + alternatives + r')"[^>]*?/?>', re.S)


def _apply(text, dynamics):
    """Return (new text, [(joint, attr, old, new)] for each attribute that changes).

    Raises ValueError for a joint the file does not hold exactly once.
    """
    changes = []
    for name, values in dynamics.items():
        found = list(_joint_pattern(name).finditer(text))
        if len(found) != 1:
            raise ValueError(f'{name}: {len(found)} <joint> elements')
        tag = found[0].group(0)
        new_tag = tag
        for attr in ATTRS:
            value = repr(values[attr])
            match = re.search(r'\s' + attr + r'="([^"]*)"', new_tag)
            old = float(match.group(1)) if match else None
            if old is not None and round(old, DECIMALS) == values[attr]:
                continue
            if match:
                new_tag = new_tag[:match.start(1)] + value + new_tag[match.end(1):]
            else:
                end = '/>' if new_tag.endswith('/>') else '>'
                new_tag = new_tag[:-len(end)].rstrip() + f' {attr}="{value}"' + end
            changes.append((name, attr, old, values[attr]))
        text = text[:found[0].start()] + new_tag + text[found[0].end():]
    return text, changes


def main():
    """Apply (or with --check, verify) the derived joint dynamics in every H1-2 MJCF."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--check', action='store_true',
                        help='write nothing; exit 1 if any file differs from the rule')
    args = parser.parse_args()
    dynamics = derived_dynamics()
    files = MJCFS + (GENERATED_MJCFS if args.check else [])
    stale = 0
    for rel in files:
        path = os.path.join(CL_ASSETS, rel)
        with open(path) as handle:
            text = handle.read()
        try:
            new_text, changes = _apply(text, dynamics)
        except ValueError as error:
            sys.exit(f'{rel}: {error}')
        for name, attr, old, new in changes:
            print(f'{rel}: {name} {attr} {old} -> {new}')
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
