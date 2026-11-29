def get_terrain_height(x, z):
    if -80.0 <= z <= 160.0:
        if x > 135.0:
            t = np.clip((x - 135.0) / 45.0, 0.0, 1.0)
            return (t ** 1.5) * 11.0 + np.sin(z * 0.04) * 1.5
        else:
            return -0.05
    else:
        r = np.sqrt(x*x + z*z)
        if r > 150.0:
            return np.clip((r - 150.0) / 50.0, 0.0, 1.0) * 8.0 + np.sin(x*0.03)*np.cos(z*0.03)*3.0
        return -0.05

import struct, json, os, math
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

def extract_pine_tree_data():
    gltf, binary = parse_glb('assets/models/raw_glb/pine_tree.glb')
    nodes = gltf['nodes']
    meshes = gltf['meshes']
    mats = get_node_hier_matrices(nodes)

    # Leaves: node 4
    n_leaves = nodes[4]
    m_leaves = meshes[n_leaves['mesh']]
    M_leaves = mats[4]
    prim_leaves = m_leaves['primitives'][0]
    pos_leaves = get_acc(gltf, binary, prim_leaves['attributes']['POSITION'])
    norm_leaves = get_acc(gltf, binary, prim_leaves['attributes']['NORMAL'])
    uv_leaves = get_acc(gltf, binary, prim_leaves['attributes']['TEXCOORD_0'])
    idx_leaves = get_acc(gltf, binary, prim_leaves['indices']).flatten()

    pos_h = np.hstack([pos_leaves, np.ones((len(pos_leaves), 1))])
    pos_leaves_w = (M_leaves @ pos_h.T).T[:, :3]
    norm_leaves_w = (M_leaves[:3, :3] @ norm_leaves.T).T
    norm_leaves_w /= np.linalg.norm(norm_leaves_w, axis=1, keepdims=True)

    # Trunk: node 6
    n_trunk = nodes[6]
    m_trunk = meshes[n_trunk['mesh']]
    M_trunk = mats[6]
    prim_trunk = m_trunk['primitives'][0]
    pos_trunk = get_acc(gltf, binary, prim_trunk['attributes']['POSITION'])
    norm_trunk = get_acc(gltf, binary, prim_trunk['attributes']['NORMAL'])
    uv_trunk = get_acc(gltf, binary, prim_trunk['attributes']['TEXCOORD_0'])
    idx_trunk = get_acc(gltf, binary, prim_trunk['indices']).flatten()

    pos_h = np.hstack([pos_trunk, np.ones((len(pos_trunk), 1))])
    pos_trunk_w = (M_trunk @ pos_h.T).T[:, :3]
    norm_trunk_w = (M_trunk[:3, :3] @ norm_trunk.T).T
    norm_trunk_w /= np.linalg.norm(norm_trunk_w, axis=1, keepdims=True)

    # Center base at Y = 0
    base_y = pos_trunk_w[:, 1].min()
    pos_leaves_w[:, 1] -= base_y
    pos_trunk_w[:, 1] -= base_y

    return {
        'leaves': (pos_leaves_w, norm_leaves_w, uv_leaves, idx_leaves),
        'trunk': (pos_trunk_w, norm_trunk_w, uv_trunk, idx_trunk)
    }

def read_spline_waypoints():
    waypoints = []
    with open('include/zero_track_spline.h', 'r') as f:
        in_spline = False
        for line in f:
            if 'g_track_spline[' in line:
                in_spline = True
                continue
            if in_spline:
                if '};' in line:
                    break
                line = line.strip().strip('{').strip('},').strip('f')
                parts = [p.strip().rstrip('f') for p in line.split(',') if p.strip()]
                if len(parts) >= 2:
                    try:
                        waypoints.append([float(parts[0]), float(parts[1])])
                    except ValueError:
                        pass
    return np.array(waypoints)

def get_terrain_height(x, z):
    waypoints = read_spline_waypoints()
    d = np.hypot(waypoints[:, 0] - x, waypoints[:, 1] - z).min()
    if d < 11.2:
        return -0.01
    t = np.clip((d - 11.2) / 38.0, 0.0, 1.0)
    h_rise = t * t * (3.0 - 2.0 * t)
    is_left_straight = 0.0
    if x > 125.0 and -60.0 <= z <= 150.0:
        z_fact = np.sin((z + 60.0) / 210.0 * np.pi)
        is_left_straight = z_fact * np.clip((x - 125.0) / 30.0, 0.0, 1.0)
    base_height = 8.5 + is_left_straight * 4.5
    noise = np.sin(x * 0.035) * np.cos(z * 0.035) * 1.8 + np.sin(x * 0.07 + z * 0.05) * 0.8
    h = h_rise * base_height + t * noise
    return max(h, -0.01)

def export_forest():
    data = extract_pine_tree_data()
    pos_l_base, norm_l_base, uv_l_base, idx_l_base = data['leaves']
    pos_t_base, norm_t_base, uv_t_base, idx_t_base = data['trunk']

    waypoints = read_spline_waypoints()
    num_wp = len(waypoints)
    print(f"Loaded {num_wp} spline waypoints")

    np.random.seed(42)
    tree_positions = []

    # 1. Left Verge Line (directly along track verge at X in [136.5, 139.5])
    for z in np.linspace(-30.0, 135.0, 24):
        x = 137.2 + np.random.uniform(-0.6, 1.0)
        tree_positions.append((x, z, np.random.uniform(0.036, 0.044)))

    # 2. Left Rolling Hillside (staggered up the green slope)
    for z in np.linspace(-28.0, 130.0, 18):
        x = 146.0 + np.random.uniform(-2.0, 3.0)
        tree_positions.append((x, z, np.random.uniform(0.035, 0.045)))
    for z in np.linspace(-32.0, 132.0, 16):
        x = 158.0 + np.random.uniform(-3.0, 3.0)
        tree_positions.append((x, z, np.random.uniform(0.036, 0.046)))
    for z in np.linspace(-25.0, 125.0, 14):
        x = 172.0 + np.random.uniform(-3.0, 4.0)
        tree_positions.append((x, z, np.random.uniform(0.038, 0.048)))

    # 3. Right Side Behind Grandstands (X in [91.0, 99.0])
    for z in np.linspace(-20.0, 130.0, 16):
        x = 94.0 + np.random.uniform(-2.5, 3.5)
        tree_positions.append((x, z, np.random.uniform(0.035, 0.044)))

    # 4. Rest of Circuit Track (distributed along spline outside straightaway)
    circuit_indices = [idx for idx in range(num_wp) if not (-40.0 <= waypoints[idx, 1] <= 140.0 and abs(waypoints[idx, 0] - 125.0) < 30.0)]
    step = max(1, len(circuit_indices) // 30)
    for c_i in circuit_indices[::step]:
        tx, tz = waypoints[c_i]
        next_i = (c_i + 1) % num_wp
        dx = waypoints[next_i, 0] - tx
        dz = waypoints[next_i, 1] - tz
        length = math.hypot(dx, dz)
        if length > 1e-4:
            nx = -dz / length
            nz = dx / length
        else:
            nx, nz = 1.0, 0.0
        for side in [-1.0, 1.0]:
            dist = 22.0 + np.random.uniform(2.0, 12.0)
            px = tx + nx * dist * side
            pz = tz + nz * dist * side
            tree_positions.append((px, pz, np.random.uniform(0.033, 0.042)))

    # Enforce strict 16.5m track corridor clearance (outside barriers at 11.0m)
    tree_positions = [
        (px, pz, scale) for px, pz, scale in tree_positions
        if np.hypot(waypoints[:, 0] - px, waypoints[:, 1] - pz).min() >= 16.5
    ]

    leaves_v, leaves_vn, leaves_vt, leaves_f = [], [], [], []
    trunk_v, trunk_vn, trunk_vt, trunk_f = [], [], [], []
    v_off_l = 0
    v_off_t = 0

    print(f"Generating {len(tree_positions)} authentic pine trees with >= 16.5m track clearance...")
    for px, pz, scale in tree_positions:
        ground_y = get_terrain_height(px, pz)
        yaw = np.random.uniform(0.0, 2.0 * math.pi)
        cy, sy = math.cos(yaw), math.sin(yaw)

        # Transform leaves
        pos_l = pos_l_base * scale
        x_new = pos_l[:, 0] * cy - pos_l[:, 2] * sy + px
        z_new = pos_l[:, 0] * sy + pos_l[:, 2] * cy + pz
        y_new = pos_l[:, 1] + ground_y
        norm_l_x = norm_l_base[:, 0] * cy - norm_l_base[:, 2] * sy
        norm_l_z = norm_l_base[:, 0] * sy + norm_l_base[:, 2] * cy
        norm_l_y = norm_l_base[:, 1]

        for p_idx in range(len(pos_l)):
            leaves_v.append(f"v {x_new[p_idx]:.4f} {y_new[p_idx]:.4f} {z_new[p_idx]:.4f}")
            leaves_vn.append(f"vn {norm_l_x[p_idx]:.4f} {norm_l_y[p_idx]:.4f} {norm_l_z[p_idx]:.4f}")
            leaves_vt.append(f"vt {uv_l_base[p_idx, 0]:.4f} {1.0 - uv_l_base[p_idx, 1]:.4f}")

        for k in range(0, len(idx_l_base), 3):
            i0_f = v_off_l + int(idx_l_base[k]) + 1
            i1_f = v_off_l + int(idx_l_base[k+1]) + 1
            i2_f = v_off_l + int(idx_l_base[k+2]) + 1
            leaves_f.append(f"f {i0_f}/{i0_f}/{i0_f} {i1_f}/{i1_f}/{i1_f} {i2_f}/{i2_f}/{i2_f}")
        v_off_l += len(pos_l)

        # Transform trunk
        pos_t = pos_t_base * scale
        x_new_t = pos_t[:, 0] * cy - pos_t[:, 2] * sy + px
        z_new_t = pos_t[:, 0] * sy + pos_t[:, 2] * cy + pz
        y_new_t = pos_t[:, 1] + ground_y
        norm_t_x = norm_t_base[:, 0] * cy - norm_t_base[:, 2] * sy
        norm_t_z = norm_t_base[:, 0] * sy + norm_t_base[:, 2] * cy
        norm_t_y = norm_t_base[:, 1]

        for p_idx in range(len(pos_t)):
            trunk_v.append(f"v {x_new_t[p_idx]:.4f} {y_new_t[p_idx]:.4f} {z_new_t[p_idx]:.4f}")
            trunk_vn.append(f"vn {norm_t_x[p_idx]:.4f} {norm_t_y[p_idx]:.4f} {norm_t_z[p_idx]:.4f}")
            trunk_vt.append(f"vt {uv_t_base[p_idx, 0]:.4f} {1.0 - uv_t_base[p_idx, 1]:.4f}")

        for k in range(0, len(idx_t_base), 3):
            i0_f = v_off_t + int(idx_t_base[k]) + 1
            i1_f = v_off_t + int(idx_t_base[k+1]) + 1
            i2_f = v_off_t + int(idx_t_base[k+2]) + 1
            trunk_f.append(f"f {i0_f}/{i0_f}/{i0_f} {i1_f}/{i1_f}/{i1_f} {i2_f}/{i2_f}/{i2_f}")
        v_off_t += len(pos_t)

    with open('assets/models/forest_leaves_real.obj', 'w') as f:
        f.write("# Authentic Pine Tree Foliage Canopy\n")
        f.write("\n".join(leaves_v) + "\n")
        f.write("\n".join(leaves_vt) + "\n")
        f.write("\n".join(leaves_vn) + "\n")
        f.write("\n".join(leaves_f) + "\n")
    print(f"Exported forest_leaves_real.obj: {v_off_l} vertices, {len(leaves_f)} faces")

    with open('assets/models/forest_trunk_real.obj', 'w') as f:
        f.write("# Authentic Pine Tree Trunks\n")
        f.write("\n".join(trunk_v) + "\n")
        f.write("\n".join(trunk_vt) + "\n")
        f.write("\n".join(trunk_vn) + "\n")
        f.write("\n".join(trunk_f) + "\n")
    print(f"Exported forest_trunk_real.obj: {v_off_t} vertices, {len(trunk_f)} faces")

if __name__ == '__main__':
    export_forest()
