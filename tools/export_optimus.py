import struct, json, os
import numpy as np

def parse_glb(path):
    with open(path, 'rb') as f:
        f.read(12)
        l1, _ = struct.unpack('<II', f.read(8))
        j = json.loads(f.read(l1).decode('utf-8'))
        l2, _ = struct.unpack('<II', f.read(8))
        b = f.read(l2)
        return j, b

COMPONENT_TYPES = {
    5120: ('b', 1), 5121: ('B', 1), 5122: ('h', 2),
    5123: ('H', 2), 5125: ('I', 4), 5126: ('f', 4),
}
TYPE_COUNTS = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}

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

gltf, binary = parse_glb('assets/models/raw_glb/tesla_optimus_gen_3.glb')
nodes = gltf['nodes']
meshes = gltf['meshes']

v_lines = []
vn_lines = []
f_lines = []
v_off = 0

# Check orientation: min z = -1.17, max z = 0, y is [-0.1, 0.1], x is [-0.2, 0.2]
# It was modeled lying down or Z-up!
# Height is ~1.8m in real life (current z dim is 1.17m).
# If we rotate X by +90 deg (or swap Y and Z), Z becomes height:
# x' = x, y' = -z, z' = y
# Scale by 1.55 to make height 1.82m!
scale = 1.55

for n in nodes:
    m_idx = n.get('mesh')
    if m_idx is None:
        continue
    mesh = meshes[m_idx]
    for prim in mesh['primitives']:
        pos = get_acc(gltf, binary, prim['attributes']['POSITION'])
        norm = get_acc(gltf, binary, prim['attributes']['NORMAL']) if 'NORMAL' in prim['attributes'] else None
        idx = get_acc(gltf, binary, prim['indices']).flatten() if 'indices' in prim else np.arange(len(pos))
        
        # Transform coords so Optimus stands upright on ground:
        # Currently: Z is from -1.17 (feet) to 0.0 (head)
        # So: y_new = (-z) * scale (feet at 0, head at 1.81m!)
        # x_new = x * scale
        # z_new = y * scale (facing forward)
        p_trans = np.zeros_like(pos)
        p_trans[:, 0] = pos[:, 0] * scale
        p_trans[:, 1] = (-pos[:, 2]) * scale
        p_trans[:, 2] = pos[:, 1] * scale
        
        for p in p_trans:
            v_lines.append(f"v {p[0]:.4f} {p[1]:.4f} {p[2]:.4f}")
            
        if norm is not None:
            n_trans = np.zeros_like(norm)
            n_trans[:, 0] = norm[:, 0]
            n_trans[:, 1] = -norm[:, 2]
            n_trans[:, 2] = norm[:, 1]
            for n_vec in n_trans:
                vn_lines.append(f"vn {n_vec[0]:.4f} {n_vec[1]:.4f} {n_vec[2]:.4f}")
                
        for k in range(0, len(idx), 3):
            i0 = v_off + int(idx[k]) + 1
            i1 = v_off + int(idx[k+1]) + 1
            i2 = v_off + int(idx[k+2]) + 1
            f_lines.append(f"f {i0}//{i0} {i1}//{i1} {i2}//{i2}")
        v_off += len(pos)

with open('assets/models/optimus_real_standing.obj', 'w') as f:
    f.write("# Real Standing Tesla Optimus Gen 3\n")
    f.write("\n".join(v_lines) + "\n")
    f.write("\n".join(vn_lines) + "\n")
    f.write("\n".join(f_lines) + "\n")

print(f"Exported standing Optimus: {v_off} vertices, {len(f_lines)} faces")
