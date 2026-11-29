def clean_and_pack_obj(in_path, out_path, max_faces=50000):
    verts = []
    normals = []
    uvs = []
    faces = []
    
    with open(in_path, 'r') as f:
        for line in f:
            if line.startswith('v '):
                verts.append([float(x) for x in line.split()[1:4]])
            elif line.startswith('vn '):
                normals.append([float(x) for x in line.split()[1:4]])
            elif line.startswith('vt '):
                uvs.append([float(x) for x in line.split()[1:3]])
            elif line.startswith('f '):
                # parse tokens
                tokens = line.split()[1:]
                f_indices = []
                for tok in tokens:
                    parts = tok.split('/')
                    v_idx = int(parts[0]) - 1
                    vt_idx = int(parts[1]) - 1 if len(parts) > 1 and parts[1] else -1
                    vn_idx = int(parts[2]) - 1 if len(parts) > 2 and parts[2] else -1
                    f_indices.append((v_idx, vt_idx, vn_idx))
                for k in range(1, len(f_indices) - 1):
                    faces.append((f_indices[0], f_indices[k], f_indices[k+1]))

    print(f"{in_path}: {len(verts)} verts, {len(faces)} tris")
    if len(faces) > max_faces:
        step = len(faces) // max_faces + 1
        faces = faces[::step]
        print(f"  Downsampled to {len(faces)} tris")

    # Collect only referenced vertices and re-index
    new_verts = []
    new_normals = []
    new_uvs = []
    vert_remap = {}
    
    new_faces = []
    for tri in faces:
        tri_remapped = []
        for corner in tri:
            if corner not in vert_remap:
                vert_remap[corner] = len(new_verts) + 1
                v_idx, vt_idx, vn_idx = corner
                new_verts.append(verts[v_idx])
                new_normals.append(normals[vn_idx] if vn_idx >= 0 and vn_idx < len(normals) else [0, 1, 0])
                new_uvs.append(uvs[vt_idx] if vt_idx >= 0 and vt_idx < len(uvs) else [0, 0])
            tri_remapped.append(vert_remap[corner])
        new_faces.append(tri_remapped)

    print(f"  Final packed: {len(new_verts)} unique vertices, {len(new_faces)} faces -> {out_path}")
    with open(out_path, 'w') as f:
        f.write("# Clean packed mesh\n")
        for v in new_verts:
            f.write(f"v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\n")
        for uv in new_uvs:
            f.write(f"vt {uv[0]:.4f} {uv[1]:.4f}\n")
        for n in new_normals:
            f.write(f"vn {n[0]:.4f} {n[1]:.4f} {n[2]:.4f}\n")
        for tri in new_faces:
            f.write(f"f {tri[0]}/{tri[0]}/{tri[0]} {tri[1]}/{tri[1]}/{tri[1]} {tri[2]}/{tri[2]}/{tri[2]}\n")

clean_and_pack_obj('assets/models/car_real.obj', 'assets/models/car_real.obj', max_faces=48000)
clean_and_pack_obj('assets/models/wheel_real.obj', 'assets/models/wheel_real.obj', max_faces=25000)
clean_and_pack_obj('assets/models/optimus_real_standing.obj', 'assets/models/optimus_real.obj', max_faces=48000)
clean_and_pack_obj('assets/models/grandstands_real.obj', 'assets/models/grandstands_real.obj', max_faces=35000)
clean_and_pack_obj('assets/models/gantry_real.obj', 'assets/models/gantry_real.obj', max_faces=20000)
clean_and_pack_obj('assets/models/pine_tree_real.obj', 'assets/models/pine_tree_real.obj', max_faces=20000)
