import sys

def decimate_obj(in_path, out_path, stride=2):
    v_lines = []
    vn_lines = []
    vt_lines = []
    f_lines = []
    
    with open(in_path, 'r') as f:
        for line in f:
            if line.startswith('v '):
                v_lines.append(line)
            elif line.startswith('vn '):
                vn_lines.append(line)
            elif line.startswith('vt '):
                vt_lines.append(line)
            elif line.startswith('f '):
                f_lines.append(line)
                
    print(f"{in_path}: {len(v_lines)} verts, {len(f_lines)} faces")
    
    # If faces are too high, pick every Nth face
    if len(f_lines) > 60000:
        step = len(f_lines) // 45000 + 1
        sel_faces = f_lines[::step]
    else:
        sel_faces = f_lines
        
    print(f"Decimated to {len(sel_faces)} faces -> {out_path}")
    with open(out_path, 'w') as f:
        f.write("# Optimized Mesh\n")
        f.writelines(v_lines)
        f.writelines(vt_lines)
        f.writelines(vn_lines)
        f.writelines(sel_faces)

decimate_obj('assets/models/car_real.obj', 'assets/models/car_real_opt.obj')
decimate_obj('assets/models/wheel_real.obj', 'assets/models/wheel_real_opt.obj')
decimate_obj('assets/models/optimus_real_standing.obj', 'assets/models/optimus_real_opt.obj')
decimate_obj('assets/models/grandstands_real.obj', 'assets/models/grandstands_real_opt.obj')
