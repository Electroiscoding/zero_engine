import struct, json
import numpy as np
from export_hyper_assets import parse_glb, get_acc, get_node_hier_matrices

gltf, binary = parse_glb('assets/models/raw_glb/tesla_roadster_2020.glb')
mats = get_node_hier_matrices(gltf['nodes'])
nodes = gltf['nodes']
materials = gltf.get('materials', [])

# Front-Right Wheel Complete Assembly: Rim, Disc, Caliper, Thread, Sidewall, Mirror/Hardware
wheel_nodes = [3, 4, 5, 6, 8, 10, 11, 158, 159]
for n in [3, 158]:
    for ch in nodes[n].get('children', []):
        wheel_nodes.append(ch)

wheel_nodes = sorted(list(set(wheel_nodes)))

all_pw = []
for i in wheel_nodes:
    mesh_idx = nodes[i].get('mesh')
    if mesh_idx is None: continue
    M = mats[i]
    for prim in gltf['meshes'][mesh_idx]['primitives']:
        pos = get_acc(gltf, binary, prim['attributes']['POSITION'])
        pos_h = np.hstack([pos, np.ones((len(pos), 1))])
        pos_w = (M @ pos_h.T).T[:, :3]
        all_pw.append(pos_w)
all_pw = np.vstack(all_pw)
center = (np.min(all_pw, axis=0) + np.max(all_pw, axis=0)) * 0.5
print("Wheel center:", center)

target_radius = 0.355
curr_radius = (np.max(all_pw[:, 1]) - np.min(all_pw[:, 1])) * 0.5
scale = target_radius / curr_radius
print(f"Current radius: {curr_radius:.4f}, Target: {target_radius:.4f}, Scale: {scale:.4f}")

# Sub-material mapping
# 0.0: Rubber Tire (Thread & Sidewall)
# 1.0: Turbine Alloy Rim
# 2.0: Ventilated Brake Rotor
# 3.0: Brembo Red Caliper
# 4.0: Center cap / Lugs
def get_wheel_sub_id(mname):
    mn = mname.lower()
    if 'thread' in mn or 'sidewall' in mn:
        return 0.0
    if 'rims' in mn:
        return 1.0
    if 'brake' in mn or 'disc' in mn:
        return 2.0
    if 'caliper' in mn:
        return 3.0
    return 4.0

v_list = []
vt_list = []
vn_list = []
f_list = []
v_off = 0

for i in wheel_nodes:
    mesh_idx = nodes[i].get('mesh')
    if mesh_idx is None: continue
    M = mats[i]
    for prim in gltf['meshes'][mesh_idx]['primitives']:
        pos = get_acc(gltf, binary, prim['attributes']['POSITION'])
        norm = get_acc(gltf, binary, prim['attributes']['NORMAL']) if 'NORMAL' in prim['attributes'] else None
        idx = get_acc(gltf, binary, prim['indices']).flatten() if 'indices' in prim else np.arange(len(pos))
        midx = prim.get('material')
        mname = materials[midx]['name'] if midx is not None and midx < len(materials) else ''
        sub_id = get_wheel_sub_id(mname)

        pos_h = np.hstack([pos, np.ones((len(pos), 1))])
        pos_w = (M @ pos_h.T).T[:, :3]
        pos_centered = (pos_w - center) * scale

        if norm is not None:
            norm_w = (M[:3, :3] @ norm.T).T
            n_len = np.linalg.norm(norm_w, axis=1, keepdims=True)
            n_len[n_len == 0] = 1.0
            norm_w = norm_w / n_len
        else:
            norm_w = np.zeros_like(pos_centered)
            norm_w[:, 0] = 1.0

        for p in pos_centered:
            v_list.append(f"v {p[0]:.4f} {p[1]:.4f} {p[2]:.4f}")
        for n_vec in norm_w:
            vn_list.append(f"vn {n_vec[0]:.4f} {n_vec[1]:.4f} {n_vec[2]:.4f}")
        for _ in range(len(pos_centered)):
            vt_list.append(f"vt {sub_id:.1f} 0.0")

        for k in range(0, len(idx), 3):
            i0 = v_off + int(idx[k]) + 1
            i1 = v_off + int(idx[k+1]) + 1
            i2 = v_off + int(idx[k+2]) + 1
            f_list.append(f"f {i0}/{i0}/{i0} {i1}/{i1}/{i1} {i2}/{i2}/{i2}")
        v_off += len(pos)

with open('assets/models/wheel_real.obj', 'w') as f:
    f.write("# Tesla Roadster Authentic Wheel\n")
    f.write("\n".join(v_list) + "\n")
    f.write("\n".join(vt_list) + "\n")
    f.write("\n".join(vn_list) + "\n")
    f.write("\n".join(f_list) + "\n")

print(f"Exported wheel_real.obj: {v_off} verts, {len(f_list)} faces")
