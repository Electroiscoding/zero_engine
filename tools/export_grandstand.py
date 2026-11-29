import json, struct, math

with open('/home/soham/Downloads/seating.glb', 'rb') as f:
    magic, version, length = struct.unpack('<4sII', f.read(12))
    chunk_len, chunk_type = struct.unpack('<II', f.read(8))
    gltf = json.loads(f.read(chunk_len).decode('utf-8'))
    bin_chunk_len, bin_chunk_type = struct.unpack('<II', f.read(8))
    binary = f.read(bin_chunk_len)

accessors = gltf['accessors']
buffer_views = gltf['bufferViews']

out_lines = []
out_lines.append("# Authentic Grandstand Arena Mesh from seating.glb\n")

vert_offset = 1
total_v = 0
total_f = 0

min_x, max_x = float('inf'), float('-inf')
min_y, max_y = float('inf'), float('-inf')
min_z, max_z = float('inf'), float('-inf')

for mesh_idx, mesh in enumerate(gltf['meshes']):
    for prim in mesh['primitives']:
        pos_acc = accessors[prim['attributes']['POSITION']]
        pos_view = buffer_views[pos_acc['bufferView']]
        pos_offset = pos_view.get('byteOffset', 0) + pos_acc.get('byteOffset', 0)
        pos_count = pos_acc['count']
        pos_data = struct.unpack(f'<{pos_count*3}f', binary[pos_offset:pos_offset + pos_count*12])

        has_norm = 'NORMAL' in prim['attributes']
        norm_data = None
        if has_norm:
            norm_acc = accessors[prim['attributes']['NORMAL']]
            norm_view = buffer_views[norm_acc['bufferView']]
            norm_offset = norm_view.get('byteOffset', 0) + norm_acc.get('byteOffset', 0)
            norm_data = struct.unpack(f'<{pos_count*3}f', binary[norm_offset:norm_offset + pos_count*12])

        has_uv = 'TEXCOORD_0' in prim['attributes']
        uv_data = None
        if has_uv:
            uv_acc = accessors[prim['attributes']['TEXCOORD_0']]
            uv_view = buffer_views[uv_acc['bufferView']]
            uv_offset = uv_view.get('byteOffset', 0) + uv_acc.get('byteOffset', 0)
            uv_data = struct.unpack(f'<{pos_count*2}f', binary[uv_offset:uv_offset + pos_count*8])

        # Write vertices
        for i in range(pos_count):
            x = pos_data[i*3]
            y = pos_data[i*3+1]
            z = pos_data[i*3+2]
            min_x, max_x = min(min_x, x), max(max_x, x)
            min_y, max_y = min(min_y, y), max(max_y, y)
            min_z, max_z = min(min_z, z), max(max_z, z)
            out_lines.append(f"v {x:.4f} {y:.4f} {z:.4f}\n")
            if has_uv:
                out_lines.append(f"vt {uv_data[i*2]:.4f} {uv_data[i*2+1]:.4f}\n")
            if has_norm:
                out_lines.append(f"vn {norm_data[i*3]:.4f} {norm_data[i*3+1]:.4f} {norm_data[i*3+2]:.4f}\n")

        idx_acc = accessors[prim['indices']]
        idx_view = buffer_views[idx_acc['bufferView']]
        idx_offset = idx_view.get('byteOffset', 0) + idx_acc.get('byteOffset', 0)
        idx_count = idx_acc['count']
        idx_comp_type = idx_acc['componentType']

        if idx_comp_type == 5123: # unsigned short
            indices = struct.unpack(f'<{idx_count}H', binary[idx_offset:idx_offset + idx_count*2])
        elif idx_comp_type == 5125: # unsigned int
            indices = struct.unpack(f'<{idx_count}I', binary[idx_offset:idx_offset + idx_count*4])
        else:
            raise ValueError(f"Unknown index type: {idx_comp_type}")

        for i in range(0, idx_count, 3):
            i0 = indices[i] + vert_offset
            i1 = indices[i+1] + vert_offset
            i2 = indices[i+2] + vert_offset
            if has_uv and has_norm:
                out_lines.append(f"f {i0}/{i0}/{i0} {i1}/{i1}/{i1} {i2}/{i2}/{i2}\n")
            elif has_norm:
                out_lines.append(f"f {i0}//{i0} {i1}//{i1} {i2}//{i2}\n")
            else:
                out_lines.append(f"f {i0} {i1} {i2}\n")

        vert_offset += pos_count
        total_v += pos_count
        total_f += idx_count // 3

with open('assets/models/grandstand_real.obj', 'w') as out_f:
    out_f.writelines(out_lines)

print(f"Exported grandstand_real.obj: {total_v} verts, {total_f} faces")
print(f"BBox: X=[{min_x:.2f}, {max_x:.2f}], Y=[{min_y:.2f}, {max_y:.2f}], Z=[{min_z:.2f}, {max_z:.2f}]")
