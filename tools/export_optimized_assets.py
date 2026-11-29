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

    # Apply parent-child propagation
    for i, n in enumerate(nodes):
        for child_idx in n.get('children', []):
            mats[child_idx] = mats[i] @ mats[child_idx]
    return mats

def export_tesla_car_and_wheel():
    gltf, binary = parse_glb('assets/models/raw_glb/tesla_roadster_2020.glb')
    nodes = gltf['nodes']
    meshes = gltf['meshes']
    mats = get_node_hier_matrices(nodes)

    # 1. Car Body (exclude wheel nodes)
    # The roadster is oriented Y up, -Z forward, X right. In Zero Engine: +Y up, +Z forward, +X right.
    # So we rotate 180 degrees around Y (X -> -X, Z -> -Z) or (Z -> -Z). Let's check:
    # car length is ~4.5m, width ~1.9m, height ~1.2m
    # In gltf, Z is front/back: min Z = -2.4, max Z = 2.21. In Zero Engine, forward is +Z.
    
    wheel_node_indices = set()
    for i, n in enumerate(nodes):
        name = n.get('name', '').lower()
        if any(w in name for w in ['wheel', 'tire', 'rim', 'thread', 'sidewall', 'brake']):
            wheel_node_indices.add(i)
            # Add all children
            def add_ch(idx):
                for ch in nodes[idx].get('children', []):
                    wheel_node_indices.add(ch)
                    add_ch(ch)
            add_ch(i)

    # Export Body
    v_lines = []
    f_lines = []
    v_off = 0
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
            
            # Transform
            pos_h = np.hstack([pos, np.ones((len(pos), 1))])
            pos_w = (M @ pos_h.T).T[:, :3]
            
            # Align to Zero Engine coordinates:
            # GLTF roadster forward is -Z or +Z? The Ft.R wheel is at Z = +1.53, so front is +Z!
            # Ground contact: min Y is -0.58. We want wheels at Y=0, car bottom at Y=0.1
            # Adjust origin so center of car is at x=0, z=0, bottom at y=0
            p_out = pos_w.copy()
            # In Zero engine, player car center is (0, 0, 0), length along Z
            for p in p_out:
                v_lines.append(f"v {p[0]:.4f} {p[1]:.4f} {p[2]:.4f}")
            if norm is not None:
                norm_w = (M[:3, :3] @ norm.T).T
                n_len = np.linalg.norm(norm_w, axis=1, keepdims=True)
                n_len[n_len == 0] = 1.0
                norm_w = norm_w / n_len
                for n_vec in norm_w:
                    v_lines.append(f"vn {n_vec[0]:.4f} {n_vec[1]:.4f} {n_vec[2]:.4f}")
            for k in range(0, len(idx), 3):
                i0 = v_off + int(idx[k]) + 1
                i1 = v_off + int(idx[k+1]) + 1
                i2 = v_off + int(idx[k+2]) + 1
                f_lines.append(f"f {i0}//{i0} {i1}//{i1} {i2}//{i2}")
            v_off += len(pos)

    with open('assets/models/car_real.obj', 'w') as f:
        f.write("# Real Tesla Roadster Body\n")
        f.write("\n".join(v_lines) + "\n")
        f.write("\n".join(f_lines) + "\n")
    print(f"Exported car_real.obj: {v_off} verts, {len(f_lines)} faces")

    # 2. Export Single Centered Front Wheel
    # Use Front Right Wheel node (node 3)
    ft_r_node = 3
    ft_r_mat = mats[ft_r_node]
    # Local center is ft_r_mat[:3, 3]
    wheel_center = ft_r_mat[:3, 3]

    wv_lines = []
    wf_lines = []
    wv_off = 0
    # Collect all children of node 3
    wheel_meshes = []
    for ch in [3] + nodes[3].get('children', []):
        m_idx = nodes[ch].get('mesh')
        if m_idx is not None:
            wheel_meshes.append((mats[ch], meshes[m_idx]))

    for M, mesh in wheel_meshes:
        for prim in mesh['primitives']:
            pos = get_acc(gltf, binary, prim['attributes']['POSITION'])
            norm = get_acc(gltf, binary, prim['attributes']['NORMAL']) if 'NORMAL' in prim['attributes'] else None
            idx = get_acc(gltf, binary, prim['indices']).flatten() if 'indices' in prim else np.arange(len(pos))

            pos_h = np.hstack([pos, np.ones((len(pos), 1))])
            pos_w = (M @ pos_h.T).T[:, :3]
            # Center the wheel around (0, 0, 0)
            pos_local = pos_w - wheel_center

            for p in pos_local:
                wv_lines.append(f"v {p[0]:.4f} {p[1]:.4f} {p[2]:.4f}")
            if norm is not None:
                norm_w = (M[:3, :3] @ norm.T).T
                n_len = np.linalg.norm(norm_w, axis=1, keepdims=True)
                n_len[n_len == 0] = 1.0
                norm_w = norm_w / n_len
                for n_vec in norm_w:
                    wv_lines.append(f"vn {n_vec[0]:.4f} {n_vec[1]:.4f} {n_vec[2]:.4f}")
            for k in range(0, len(idx), 3):
                i0 = wv_off + int(idx[k]) + 1
                i1 = wv_off + int(idx[k+1]) + 1
                i2 = wv_off + int(idx[k+2]) + 1
                wf_lines.append(f"f {i0}//{i0} {i1}//{i1} {i2}//{i2}")
            wv_off += len(pos)

    with open('assets/models/wheel_real.obj', 'w') as f:
        f.write("# Real Tesla Roadster Wheel & Rim\n")
        f.write("\n".join(wv_lines) + "\n")
        f.write("\n".join(wf_lines) + "\n")
    print(f"Exported wheel_real.obj: {wv_off} verts, {len(wf_lines)} faces")

if __name__ == '__main__':
    export_tesla_car_and_wheel()
