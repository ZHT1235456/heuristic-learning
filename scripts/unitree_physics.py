"""Rebuild the portable collision MJCF from the official Unitree 29-DoF G1.
Usage: python scripts/unitree_physics.py PATH_TO_UNITREE_MUJOCO
Requires NumPy and SciPy. The app uses the checked-in export directly.
"""
from pathlib import Path
from xml.etree import ElementTree as ET
import sys
import numpy as np
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parent.parent
REVISION = '1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d'


def stl_points(file):
    record = np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    return np.fromfile(file, record, offset=84)['v'].reshape(-1, 3)


def export(repo):
    source = repo / 'unitree_robots' / 'g1'
    robot = ET.parse(source / 'g1_29dof.xml').getroot()
    robot.find('compiler').attrib.pop('meshdir')
    robot.insert(1, ET.Element('option', timestep='0.001', gravity='0 0 -9.81',
                              integrator='RK4', cone='elliptic', impratio='10',
                              iterations='40', tolerance='1e-10'))
    world = robot.find('worldbody')
    world.insert(0, ET.Element('geom', name='ground', type='plane', size='0 0 0.05',
                               friction='1.25 .005 .0001', priority='1',
                               solref='.0035 1', solimp='.94 .985 .002'))
    robot.remove(robot.find('sensor'))
    for body in world.iter('body'):
        for geom in body.findall('geom'):
            if geom.get('contype') == '0' and geom.get('conaffinity') == '0':
                body.remove(geom)
    # For collision MuJoCo uses convex hulls. Retain all their extreme STL
    # vertices, including on hands and torso. Visual meshes are loaded separately.
    assets = robot.find('asset')
    used = {g.get('mesh') for g in world.iter('geom')}
    for mesh in assets.findall('mesh'):
        if mesh.get('name') not in used:
            assets.remove(mesh)
            continue
        file = source / 'meshes' / mesh.attrib.pop('file')
        points = np.unique(stl_points(file), axis=0)
        hull = points[ConvexHull(points).vertices]
        mesh.set('vertex', ' '.join(f'{v:.9g}' for v in hull.ravel()))
    robot.insert(0, ET.Comment(f' Unitree Robotics / unitree_mujoco @ {REVISION} / BSD-3-Clause, see licenses/Unitree-BSD-3-Clause.txt '))
    ET.indent(robot)
    ET.ElementTree(robot).write(ROOT / 'src/sim/g1.xml', encoding='utf-8')


if __name__ == '__main__':
    export(Path(sys.argv[1]))
