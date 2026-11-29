import struct, json, os, sys
import numpy as np
from PIL import Image

COMPONENT_TYPES = {
    5120: ('b', 1), # BYTE
    5121: ('B', 1), # UNSIGNED_BYTE
    5122: ('h', 2), # SHORT
    5123: ('H', 2), # UNSIGNED_SHORT
    5125: ('I', 4), # UNSIGNED_INT
    5126: ('f', 4), # FLOAT
}

TYPE_COUNTS = {
    'SCALAR': 1,
    'VEC2': 2,
    'VEC3': 3,
    'VEC4': 4,
    'MAT4': 16,
}

def parse_glb(glb_path):
    with open(glb_path, 'rb') as f:
        magic, version, total_len = struct.unpack('<4sII', f.read(12))
        assert magic == b'glTF'
        chunk_len, chunk_type = struct.unpack('<II', f.read(8))
        json_data = json.loads(f.read(chunk_len).decode('utf-8'))
        
        chunk_len2, chunk_type2 = struct.unpack('<II', f.read(8))
        bin_data = f.read(chunk_len2)
        return json_data, bin_data

def get_accessor_data(gltf, binary, acc_idx):
    acc = gltf['accessors'][acc_idx]
    bv = gltf['bufferViews'][acc['bufferView']]
    
    offset = bv.get('byteOffset', 0) + acc.get('byteOffset', 0)
    count = acc['count']
    comp_type = acc['componentType']
    type_str = acc['type']
    
    fmt_char, comp_size = COMPONENT_TYPES[comp_type]
    num_comps = TYPE_COUNTS[type_str]
    stride = bv.get('byteStride', num_comps * comp_size)
    
    data = []
    for i in range(count):
        elem_offset = offset + i * stride
        raw = binary[elem_offset : elem_offset + num_comps * comp_size]
        vals = struct.unpack('<' + fmt_char * num_comps, raw)
        if num_comps == 1:
            data.append(vals[0])
        else:
            data.append(vals)
    return np.array(data)

def extract_textures(gltf, binary, out_dir, prefix):
    os.makedirs(out_dir, exist_ok=True)
    images = gltf.get('images', [])
    tex_paths = []
    for i, img in enumerate(images):
        bv = gltf['bufferViews'][img['bufferView']]
        offset = bv.get('byteOffset', 0)
        length = bv['byteLength']
        raw_img = binary[offset : offset + length]
        ext = 'png' if 'png' in img.get('mimeType', 'png') else 'jpg'
        out_name = f"{prefix}_tex_{i}.{ext}"
        out_path = os.path.join(out_dir, out_name)
        with open(out_path, 'wb') as f_out:
            f_out.write(raw_img)
        tex_paths.append(out_path)
    return tex_paths

print("Helper functions ready")

def convert_glb_to_obj(glb_path, out_obj_path, scale=1.0, rotate_x_neg90=False, filter_mesh_names=None, exclude_mesh_names=None):
    gltf, binary = parse_glb(glb_path)
    
    # Extract textures
    base_name = os.path.splitext(os.path.basename(out_obj_path))[0]
    out_dir = os.path.dirname(out_obj_path)
    extract_textures(gltf, binary, os.path.join(out_dir, '../textures'), base_name)
    
    # We will accumulate vertices, normals, uvs, and faces
    all_verts = []
    all_normals = []
    all_uvs = []
    all_faces = [] # list of (v1, vt1, vn1, v2, vt2, vn2, v3, vt3, vn3) 1-indexed
    
    v_offset = 0
    vt_offset = 0
    vn_offset = 0
    
    # Traverse nodes to get world/local transforms
    meshes = gltf.get('meshes', [])
    nodes = gltf.get('nodes', [])
    
    # Map mesh index to node transforms
    # Simple hierarchy flattening
    def get_node_matrix(node):
        # returns 4x4 matrix
        m = np.identity(4)
        if 'matrix' in node:
            m = np.array(node['matrix']).reshape(4, 4).T
        else:
            if 'scale' in node:
                s = np.diag(node['scale'] + [1.0])
                m = m @ s
            if 'rotation' in node:
                # quat [x, y, z, w]
                qx, qy, qz, qw = node['rotation']
                R = np.array([
                    [1 - 2*(qy**2 + qz**2), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw), 0],
                    [2*(qx*qy + qz*qw), 1 - 2*(qx**2 + qz**2), 2*(qy*qz - qx*qw), 0],
                    [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx**2 + qy**2), 0],
                    [0, 0, 0, 1]
                ])
                m = R @ m
            if 'translation' in node:
                T = np.identity(4)
                T[0:3, 3] = node['translation']
                m = T @ m
        return m

    # For each node with a mesh
    for node_idx, node in enumerate(nodes):
        mesh_idx = node.get('mesh')
        if mesh_idx is None:
            continue
        mesh_name = node.get('name', meshes[mesh_idx].get('name', f'mesh_{mesh_idx}'))
        
        if filter_mesh_names:
            if not any(f.lower() in mesh_name.lower() for f in filter_mesh_names):
                continue
        if exclude_mesh_names:
            if any(e.lower() in mesh_name.lower() for e in exclude_mesh_names):
                continue
                
        mat = get_node_matrix(node)
        mesh = meshes[mesh_idx]
        
        for prim in mesh.get('primitives', []):
            attrs = prim.get('attributes', {})
            pos_acc = attrs.get('POSITION')
            norm_acc = attrs.get('NORMAL')
            uv_acc = attrs.get('TEXCOORD_0')
            idx_acc = prim.get('indices')
            
            if pos_acc is None:
                continue
                
            positions = get_accessor_data(gltf, binary, pos_acc)
            normals = get_accessor_data(gltf, binary, norm_acc) if norm_acc is not None else None
            uvs = get_accessor_data(gltf, binary, uv_acc) if uv_acc is not None else None
            
            # Apply node matrix & scale
            pos_h = np.hstack([positions, np.ones((len(positions), 1))])
            pos_trans = (mat @ pos_h.T).T[:, :3] * scale
            
            if rotate_x_neg90:
                # Y -> Z, Z -> -Y
                y_temp = pos_trans[:, 1].copy()
                pos_trans[:, 1] = pos_trans[:, 2]
                pos_trans[:, 2] = -y_temp
                
            if normals is not None:
                # Normal matrix (inverse transpose of upper 3x3)
                norm_mat = np.linalg.inv(mat[:3, :3]).T
                norm_trans = (norm_mat @ normals.T).T
                # Normalize
                norms_len = np.linalg.norm(norm_trans, axis=1, keepdims=True)
                norms_len[norms_len == 0] = 1.0
                norm_trans = norm_trans / norms_len
                if rotate_x_neg90:
                    y_temp = norm_trans[:, 1].copy()
                    norm_trans[:, 1] = norm_trans[:, 2]
                    norm_trans[:, 2] = -y_temp
            else:
                norm_trans = np.zeros_like(pos_trans)
                norm_trans[:, 1] = 1.0
                
            if uvs is None:
                uvs = np.zeros((len(positions), 2))
                
            # Indices
            if idx_acc is not None:
                indices = get_accessor_data(gltf, binary, idx_acc).flatten()
            else:
                indices = np.arange(len(positions))
                
            curr_v_start = v_offset + 1
            for p in pos_trans:
                all_verts.append(f"v {p[0]:.6f} {p[1]:.6f} {p[2]:.6f}")
            for n in norm_trans:
                all_normals.append(f"vn {n[0]:.4f} {n[1]:.4f} {n[2]:.4f}")
            for u in uvs:
                all_uvs.append(f"vt {u[0]:.4f} {1.0 - u[1]:.4f}")
                
            for k in range(0, len(indices), 3):
                i0 = curr_v_start + int(indices[k])
                i1 = curr_v_start + int(indices[k+1])
                i2 = curr_v_start + int(indices[k+2])
                all_faces.append(f"f {i0}/{i0}/{i0} {i1}/{i1}/{i1} {i2}/{i2}/{i2}")
                
            v_offset += len(positions)
            
    print(f"Writing {out_obj_path}: {len(all_verts)} vertices, {len(all_faces)} faces")
    with open(out_obj_path, 'w') as f:
        f.write(f"# Exported from {os.path.basename(glb_path)}\n")
        f.write("\n".join(all_verts) + "\n")
        f.write("\n".join(all_uvs) + "\n")
        f.write("\n".join(all_normals) + "\n")
        f.write("\n".join(all_faces) + "\n")
        
print("Full converter ready")
