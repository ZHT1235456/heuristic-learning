"""Export the G1 visual links for Three in body-local coordinates.
Run in the repo root with python scripts/unitree_visual.py PATH_TO_UNITREE_MUJOCO
Needs NumPy, SciPy, trimesh and embreex only when rebuilding the GLB.
"""
from collections import defaultdict
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

from embreex.mesh_construction import TriangleMesh
from embreex.rtcore_scene import EmbreeScene
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
import trimesh as tr

from unitree_physics import ROOT, REVISION


def components(mesh):
    edges = mesh.edges_unique
    n = len(mesh.vertices)
    g = coo_matrix((np.ones(len(edges)), edges.T), shape=(n, n))
    return connected_components(g, directed=False)[1]


def finish(name, part):
    a, b = part.bounds * 1000
    size = b - a
    if name == 'head_link':
        return 'visor'
    if name == 'logo_link':
        return 'ink'
    if name == 'torso_link':
        if size[2] > 250:
            return 'ceramic'
        if size[2] > 40 and a[1] > 50:
            return 'slate'
        return 'carbon'
    if name.endswith('rubber_hand'):
        return 'grip'
    if name.endswith('ankle_roll_link'):
        if b[2] < -25:
            return 'grip'
        if b[2] < -8:
            return 'carbon'
        return 'slate' if size[0] > 80 else 'steel'
    if name.endswith('knee_link'):
        if size[2] > 300:
            return 'ceramic'
        if a[0] > 30 and b[0] > 55:
            return 'silver'
        if size[2] > 145:
            return 'steel'
        return 'slate'
    if name.endswith('hip_yaw_link'):
        if size[2] > 200:
            return 'ceramic'
        return 'steel' if size[2] > 20 else 'slate'
    if name.endswith('hip_roll_link'):
        return 'silver' if size[2] > 100 else 'steel'
    if name.endswith('shoulder_yaw_link'):
        return 'ceramic' if size[2] > 100 else 'steel'
    if name.endswith(('ankle_pitch_link', 'wrist_pitch_link', 'wrist_roll_link')):
        return 'steel'
    if name.endswith(('hip_pitch_link', 'waist_roll_link', 'waist_yaw_link', 'waist_support_link', 'pelvis')):
        return 'carbon'
    return 'ceramic'


def ambient(scene, mesh, samples=72):
    # Cosine-weighted hemisphere quadrature, in metres. Bake local cavities
    # only, so moving joints cannot leave painted-on shadows on nearby parts.
    n = mesh.vertex_normals.astype(np.float32)
    tangent = np.cross(n, np.where((abs(n[:, 0]) > .8)[:, None],
                       [0., 1., 0.], [1., 0., 0.])).astype(np.float32)
    tangent /= np.maximum(np.linalg.norm(tangent, axis=1, keepdims=True), 1e-8)
    cross = np.cross(n, tangent)
    starts = np.ascontiguousarray(mesh.vertices.astype(np.float32) + .00015 * n)
    light = np.zeros(len(n))
    for i in range(samples):
        angle = i * np.pi * (3 - np.sqrt(5))
        radius = np.sqrt((i + .5) / samples)
        direction = n * np.sqrt(1 - radius * radius) + radius * (
            tangent * np.sin(angle) + cross * np.cos(angle))
        hit = scene.run(starts, np.ascontiguousarray(direction, dtype=np.float32), query='DISTANCE')
        light += np.clip(hit, 0, .027) / .027
    ao = .24 + .76 * (light / samples) ** 1.35
    colors = np.full((len(n), 4), 255, dtype=np.uint8)
    colors[:, :3] = np.rint(ao[:, None] * 255)
    return colors


def export(repo):
    source = repo / 'unitree_robots' / 'g1'
    xml = ET.parse(source / 'g1_29dof.xml')
    files = {m.get('name'): m.get('file') for m in xml.findall('./asset/mesh')}
    result = tr.Scene()
    result.metadata = {'source': 'unitreerobotics/unitree_mujoco', 'revision': REVISION,
                       'license': 'BSD-3-Clause'}
    for body in xml.iter('body'):
        grouped = defaultdict(list)
        for g in body.findall('geom'):
            if g.get('contype') != '0' or g.get('conaffinity') != '0':
                continue
            name = g.get('mesh')
            mesh = tr.load_mesh(source / 'meshes' / files[name])
            assert g.get('quat', '1 0 0 0') == '1 0 0 0'
            translation = np.fromstring(g.get('pos', '0 0 0'), sep=' ')
            labels = components(mesh)[mesh.faces[:, 0]]
            for label in np.unique(labels):
                part = mesh.submesh([labels == label], append=True, repair=False)
                material = finish(name, part)
                # Right-handed cyclic basis, identical to the pose buffer.
                part.vertices = (part.vertices + translation)[:, [1, 2, 0]]
                grouped[material].append(part)
        merged = {k: tr.util.concatenate(v) for k, v in grouped.items()}
        scene = EmbreeScene()
        whole = tr.util.concatenate(list(merged.values()))
        triangles = TriangleMesh(scene, whole.vertices.astype('f4'), whole.faces.astype('i4'))
        for material, mesh in merged.items():
            smooth = tr.graph.smooth_shade(mesh, angle=np.radians(36), facet_minarea=None)
            assert len(smooth.faces) == len(mesh.faces)
            smooth.visual.vertex_colors = ambient(scene, smooth)
            key = f"{body.get('name')}__{material}"
            result.add_geometry(smooth, node_name=key, geom_name=key)
        del triangles
        print(body.get('name'), len(whole.faces), *merged, flush=True)
    output = ROOT / 'src/assets/unitree-g1.glb'
    output.write_bytes(tr.exchange.gltf.export_glb(result, include_normals=True))
    print(output, output.stat().st_size)


if __name__ == '__main__':
    export(Path(sys.argv[1]))
