def process_wheel(in_path, out_path):
    verts = []
    lines = []
    with open(in_path, 'r') as f:
        for line in f:
            if line.startswith('v '):
                verts.append([float(x) for x in line.split()[1:4]])
            lines.append(line)
            
    min_v = [min(v[i] for v in verts) for i in range(3)]
    max_v = [max(v[i] for v in verts) for i in range(3)]
    center = [(min_v[i] + max_v[i]) * 0.5 for i in range(3)]
    print('Current center:', center)
    
    with open(out_path, 'w') as f:
        for line in lines:
            if line.startswith('v '):
                parts = [float(x) for x in line.split()[1:4]]
                # Center x, y, z
                cx = parts[0] - center[0]
                cy = parts[1] - center[1]
                cz = parts[2] - center[2]
                f.write(f"v {cx:.4f} {cy:.4f} {cz:.4f}\n")
            else:
                f.write(line)
    print('Recentered wheel written to:', out_path)

process_wheel('assets/models/wheel_real.obj', 'assets/models/wheel_real.obj')
