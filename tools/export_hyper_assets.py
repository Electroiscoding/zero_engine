import struct, json, os
import numpy as np

COMPONENT_TYPES = {
    5120: ('b', 1),
    5121: ('B', 1),
    5122: ('h', 2),
    5123: ('H', 2),
    5125: ('I', 4),
    5126: ('f', 4),
}
TYPE_COUNTS = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}

def parse_glb(path):
    with open(path, 'rb') as f:
        f.read(12)
        l1, _ = struct.unpack('<II', f.read(8))
        j = json.loads(f.read(l1).decode('utf-8'))
        l2, _ = struct.unpack('<II', f.read(8))
        b = f.read(l2)
        return j, b

def get_acc(gltf, binary, idx):
    acc = gltf['accessors'][idx]
    bv = gltf['bufferViews'][acc['bufferView']]
    offset = bv.get('byteOffset', 0) + acc.get('byteOffset', 0)
    count = acc['count']
    fmt, sz = COMPONENT_TYPES[acc['componentType']]
    nc = TYPE_COUNTS[acc['type']]
    stride = bv.get('byteStride', nc * sz)
    res = []
    for i in range(count):
        raw = binary[offset + i*stride : offset + i*stride + nc*sz]
        vals = struct.unpack('<' + fmt*nc, raw)
        res.append(vals[0] if nc == 1 else vals)
    return np.array(res)

def get_node_hier_matrices(nodes):
    mats = [np.identity(4) for _ in nodes]
    for i, n in enumerate(nodes):
        if 'matrix' in n:
            m = np.array(n['matrix']).reshape(4, 4).T
        else:
            m = np.identity(4)
            if 'scale' in n:
                m = m @ np.diag(n['scale'] + [1.0])
            if 'rotation' in n:
                qx, qy, qz, qw = n['rotation']
                R = np.array([
                    [1 - 2*(qy**2 + qz**2), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw), 0],
                    [2*(qx*qy + qz*qw), 1 - 2*(qx**2 + qz**2), 2*(qy*qz - qx*qw), 0],
                    [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx**2 + qy**2), 0],
                    [0, 0, 0, 1]
                ])
                m = R @ m
            if 'translation' in n:
                T = np.identity(4)
                T[0:3, 3] = n['translation']
                m = T @ m
        mats[i] = m

    for i, n in enumerate(nodes):
        for child_idx in n.get('children', []):
            mats[child_idx] = mats[i] @ mats[child_idx]
    return mats

def export_tesla_car():
    gltf, binary = parse_glb('assets/models/raw_glb/tesla_roadster_2020.glb')
    nodes = gltf['nodes']
    meshes = gltf['meshes']
    materials = gltf.get('materials', [])
    mats = get_node_hier_matrices(nodes)

    wheel_node_indices = set()
    for i, n in enumerate(nodes):
        name = n.get('name', '').lower()
        if any(w in name for w in ['wheel', 'tire', 'rim', 'thread', 'sidewall', 'brake']):
            wheel_node_indices.add(i)
            def add_ch(idx):
                for ch in nodes[idx].get('children', []):
                    wheel_node_indices.add(ch)
                    add_ch(ch)
            add_ch(i)

    # Sub-material mapping
    # 0.0: Car Paint
    # 1.0: Tinted Glass
    # 2.0: Carbon Fiber
    # 3.0: Black Trim / Grill
    # 4.0: Chrome / Mirror
    # 5.0: Headlights
    # 6.0: Taillights
    # 7.0: Amber Indicators
    # 8.0: Cockpit Interior / Seats
    # 9.0: License plate
    def get_sub_mat_id(mat_name):
        mn = mat_name.lower()
        if 'car_main_paint' in mn:
            return 0.0
        if 'glass_mid_tint' in mn or 'glass_clear' in mn or 'glass_tint_max' in mn or 'ior_1' in mn:
            return 1.0
        if 'carbon_fibre' in mn:
            return 2.0
        if 'grill' in mn or 'metal - black rough' in mn or 'non_lustrous_metal' in mn:
            return 3.0
        if 'chrome' in mn or 'mirror' in mn:
            return 4.0
        if 'headlight' in mn:
            return 5.0
        if 'rear_lights' in mn:
            return 6.0
        if 'amber' in mn or 'indicator' in mn:
            return 7.0
        if 'interior' in mn or 'seats' in mn:
            return 8.0
        if 'licence' in mn or 'plate' in mn:
            return 9.0
        return 0.0

    v_list = []
    vn_list = []
    vt_list = []
    f_list = []
    v_off = 0

    # Scale and translation to match physics chassis:
    # Front wheel well at Z = 1.35, Rear at Z = -1.30, Center at Z = 0.025
    scale = 0.908
    z_offset = -0.065
    y_offset = -0.285 # Lower chassis so tires sit at Y=0 ground level

    for i, n in enumerate(nodes):
        if i in wheel_node_indices:
            continue
        mesh_idx = n.get('mesh')
        if mesh_idx is None:
            continue
        M = mats[i]
        mesh = meshes[mesh_idx]
        for prim in mesh['primitives']:
            pos = get_acc(gltf, binary, prim['attributes']['POSITION'])
            norm = get_acc(gltf, binary, prim['attributes']['NORMAL']) if 'NORMAL' in prim['attributes'] else None
            idx = get_acc(gltf, binary, prim['indices']).flatten() if 'indices' in prim else np.arange(len(pos))
            midx = prim.get('material')
            mname = materials[midx]['name'] if midx is not None and midx < len(materials) else ''
            sub_id = get_sub_mat_id(mname)

            # Transform positions
            pos_h = np.hstack([pos, np.ones((len(pos), 1))])
            pos_w = (M @ pos_h.T).T[:, :3]
            pos_w[:, 0] *= scale
            pos_w[:, 1] = (pos_w[:, 1] + y_offset) * scale
            pos_w[:, 2] = (pos_w[:, 2] + z_offset) * scale

            # Normals
            if norm is not None:
                norm_w = (M[:3, :3] @ norm.T).T
                n_len = np.linalg.norm(norm_w, axis=1, keepdims=True)
                n_len[n_len == 0] = 1.0
                norm_w = norm_w / n_len
            else:
                norm_w = np.zeros_like(pos_w)
                norm_w[:, 1] = 1.0

            for p in pos_w:
                v_list.append(f"v {p[0]:.4f} {p[1]:.4f} {p[2]:.4f}")
            for n_vec in norm_w:
                vn_list.append(f"vn {n_vec[0]:.4f} {n_vec[1]:.4f} {n_vec[2]:.4f}")
            for _ in range(len(pos_w)):
                vt_list.append(f"vt {sub_id:.1f} 0.0")

            for k in range(0, len(idx), 3):
                i0 = v_off + int(idx[k]) + 1
                i1 = v_off + int(idx[k+1]) + 1
                i2 = v_off + int(idx[k+2]) + 1
                f_list.append(f"f {i0}/{i0}/{i0} {i1}/{i1}/{i1} {i2}/{i2}/{i2}")
            v_off += len(pos)

    with open('assets/models/car_real.obj', 'w') as f:
        f.write("# Hyper-Quality Tesla Roadster Body with Material IDs\n")
        f.write("\n".join(v_list) + "\n")
        f.write("\n".join(vt_list) + "\n")
        f.write("\n".join(vn_list) + "\n")
        f.write("\n".join(f_list) + "\n")
    print(f"Exported car_real.obj: {v_off} vertices, {len(f_list)} faces")

def export_wheel():
    gltf, binary = parse_glb('assets/models/raw_glb/tesla_roadster_2020.glb')
    nodes = gltf['nodes']
    meshes = gltf['meshes']
    materials = gltf.get('materials', [])
    mats = get_node_hier_matrices(nodes)

    # Sub-material mapping for wheels
    # 0.0: Rubber Tire (Thread & Sidewall)
    # 1.0: Magnesium Alloy Rim & Spokes
    # 2.0: Steel Ventilated Brake Disc
    # 3.0: Brembo Red Caliper
    # 4.0: Hardware / Hub / Center cap
    def get_wheel_mat_id(mname):
        mn = mname.lower()
        if 'thread' in mn or 'sidewall' in mn:
            return 0.0 # Rubber tire
        if 'rims' in mn:
            return 1.0 # Alloy rim
        if 'brake_disc' in mn or 'brake disc' in mn:
            return 2.0 # Ventilated rotor
        if 'caliper' in mn:
            return 3.0 # Red caliper
        return 4.0 # Mirror / hardware / center lock

    wheel_nodes = [4, 5, 6, 8, 10, 11, 159]
    wheel_center = mats[3][:3, 3]

    # Raw radius in YZ is 0.32502m. Scale to target_r = 0.370m (matching ZERO_TIRE_RADIUS)
    raw_r = 0.32501966
    target_r = 0.370
    scale = target_r / raw_r
    # Center X around tire midpoint (0.0592m offset from hardpoint)
    x_center_offset = 0.05927

    v_list = []
    vn_list = []
    vt_list = []
    f_list = []
    v_off = 0

    for n_idx in wheel_nodes:
        n = nodes[n_idx]
        mesh_idx = n.get('mesh')
        if mesh_idx is None:
            continue
        M = mats[n_idx]
        mesh = meshes[mesh_idx]
        for prim in mesh['primitives']:
            pos = get_acc(gltf, binary, prim['attributes']['POSITION'])
            norm = get_acc(gltf, binary, prim['attributes']['NORMAL']) if 'NORMAL' in prim['attributes'] else None
            idx = get_acc(gltf, binary, prim['indices']).flatten() if 'indices' in prim else np.arange(len(pos))
            midx = prim.get('material')
            mname = materials[midx]['name'] if midx is not None and midx < len(materials) else ''
            sub_id = get_wheel_mat_id(mname)

            pos_h = np.hstack([pos, np.ones((len(pos), 1))])
            pos_w = (M @ pos_h.T).T[:, :3]
            pos_local = pos_w - wheel_center
            pos_local[:, 0] -= x_center_offset
            pos_scaled = pos_local * scale

            if norm is not None:
                norm_w = (M[:3, :3] @ norm.T).T
                n_len = np.linalg.norm(norm_w, axis=1, keepdims=True)
                n_len[n_len == 0] = 1.0
                norm_w = norm_w / n_len
            else:
                norm_w = np.zeros_like(pos_scaled)
                norm_w[:, 0] = 1.0

            for p in pos_scaled:
                v_list.append(f"v {p[0]:.4f} {p[1]:.4f} {p[2]:.4f}")
            for n_vec in norm_w:
                vn_list.append(f"vn {n_vec[0]:.4f} {n_vec[1]:.4f} {n_vec[2]:.4f}")
            for _ in range(len(pos_scaled)):
                vt_list.append(f"vt {sub_id:.1f} 0.0")

            for k in range(0, len(idx), 3):
                i0 = v_off + int(idx[k]) + 1
                i1 = v_off + int(idx[k+1]) + 1
                i2 = v_off + int(idx[k+2]) + 1
                f_list.append(f"f {i0}/{i0}/{i0} {i1}/{i1}/{i1} {i2}/{i2}/{i2}")
            v_off += len(pos)

    with open('assets/models/wheel_real.obj', 'w') as f:
        f.write("# Factory Tesla Roadster Wheel with PBR Tire, Turbine Rim, Calipers\n")
        f.write("\n".join(v_list) + "\n")
        f.write("\n".join(vt_list) + "\n")
        f.write("\n".join(vn_list) + "\n")
        f.write("\n".join(f_list) + "\n")
    print(f"Exported wheel_real.obj: {v_off} vertices, {len(f_list)} faces")

if __name__ == '__main__':
    export_tesla_car()
    export_wheel()
