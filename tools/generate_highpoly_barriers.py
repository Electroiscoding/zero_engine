import math

# 1. Generate Armco W-beam Guardrail with I-beam steel posts (armco_barrier_segment.obj)
# Standard W-beam cross section (height: ~0.55m, depth: 0.10m, length: 4.0m)
def generate_armco_guardrail(filename):
    lines = ["# High-Poly Galvanized W-Beam Armco Barrier\n"]
    verts = []
    uvs = []
    normals = []
    faces = []
    
    # W-beam profile (y, z)
    profile = [
        (0.60, 0.00),
        (0.58, 0.02),
        (0.50, 0.09),
        (0.42, 0.09),
        (0.35, 0.01),
        (0.28, 0.09),
        (0.20, 0.09),
        (0.12, 0.02),
        (0.10, 0.00)
    ]
    
    steps_x = 32
    length = 4.0
    for i in range(steps_x + 1):
        x = (i / steps_x - 0.5) * length
        u = i / steps_x * 2.0
        for j, (y, z) in enumerate(profile):
            v = j / (len(profile) - 1)
            verts.append((x, y, z))
            uvs.append((u, v))
            normals.append((0.0, 0.0, 1.0))
            
    stride = len(profile)
    for i in range(steps_x):
        for j in range(len(profile) - 1):
            p0 = i * stride + j + 1
            p1 = (i + 1) * stride + j + 1
            p2 = (i + 1) * stride + j + 2
            p3 = i * stride + j + 2
            faces.append((p0, p1, p2))
            faces.append((p0, p2, p3))
            
    # Add two galvanized I-beam steel posts at x = -1.5 and x = +1.5
    for post_x in [-1.5, 1.5]:
        base_idx = len(verts) + 1
        # I-beam cross section
        post_profile = [
            (-0.06, -0.05), (0.06, -0.05), (0.06, -0.03), (0.01, -0.03),
            (0.01, 0.03), (0.06, 0.03), (0.06, 0.05), (-0.06, 0.05),
            (-0.06, 0.03), (-0.01, 0.03), (-0.01, -0.03), (-0.06, -0.03)
        ]
        # Extrude from y = 0 to y = 0.65
        for y_lvl in [0.0, 0.65]:
            for pz, px in post_profile:
                verts.append((post_x + px, y_lvl, pz - 0.06))
                uvs.append((px * 5.0, y_lvl * 2.0))
                normals.append((0.0, 0.0, -1.0))
        n_p = len(post_profile)
        for k in range(n_p):
            k_next = (k + 1) % n_p
            p0 = base_idx + k
            p1 = base_idx + k_next
            p2 = base_idx + n_p + k_next
            p3 = base_idx + n_p + k
            faces.append((p0, p1, p2))
            faces.append((p0, p2, p3))

    with open(filename, 'w') as f:
        f.writelines(lines)
        for v in verts:
            f.write(f"v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\n")
        for vt in uvs:
            f.write(f"vt {vt[0]:.4f} {vt[1]:.4f}\n")
        for vn in normals:
            f.write(f"vn {vn[0]:.4f} {vn[1]:.4f} {vn[2]:.4f}\n")
        for fc in faces:
            f.write(f"f {fc[0]}/{fc[0]}/{fc[0]} {fc[1]}/{fc[1]}/{fc[1]} {fc[2]}/{fc[2]}/{fc[2]}\n")
    print(f"Generated {filename}: {len(verts)} verts, {len(faces)} faces")

# 2. Generate Torus Racing Slick Tire (single_tire.obj & tire_stack.obj)
def generate_tire_mesh(filename, stack_count=1):
    lines = ["# High-Poly Vulcanized Racing Slick Tire\n"]
    verts = []
    uvs = []
    normals = []
    faces = []
    
    # Outer radius 0.35m, inner rim 0.22m, tread width 0.26m
    r_major = 0.285
    r_minor_y = 0.13
    r_minor_z = 0.065
    
    segs_around = 24
    segs_tread = 16
    
    for stack_i in range(stack_count):
        y_offset = stack_i * 0.26 + 0.13
        # Slight jitter for authentic stacked look
        x_jitter = (0.015 if stack_i % 2 == 1 else -0.015) if stack_count > 1 else 0.0
        z_jitter = (0.01 if stack_i % 2 == 1 else -0.01) if stack_count > 1 else 0.0
        base_v = len(verts) + 1
        
        for i in range(segs_around + 1):
            theta = (i / segs_around) * 2.0 * math.pi
            cos_t = math.cos(theta)
            sin_t = math.sin(theta)
            
            for j in range(segs_tread + 1):
                phi = (j / segs_tread) * 2.0 * math.pi
                # Squarish profile for racing slick
                cos_p = math.cos(phi)
                sin_p = math.sin(phi)
                
                # Tread profile shaping
                ry = r_minor_y * sin_p
                rx = (r_major + r_minor_z * cos_p) * cos_t
                rz = (r_major + r_minor_z * cos_p) * sin_t
                
                verts.append((rx + x_jitter, ry + y_offset, rz + z_jitter))
                uvs.append((i / segs_around * 4.0, j / segs_tread))
                normals.append((cos_p * cos_t, sin_p, cos_p * sin_t))
                
        stride = segs_tread + 1
        for i in range(segs_around):
            for j in range(segs_tread):
                p0 = base_v + i * stride + j
                p1 = base_v + (i + 1) * stride + j
                p2 = base_v + (i + 1) * stride + j + 1
                p3 = base_v + i * stride + j + 1
                faces.append((p0, p1, p2))
                faces.append((p0, p2, p3))
                
    with open(filename, 'w') as f:
        f.writelines(lines)
        for v in verts:
            f.write(f"v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\n")
        for vt in uvs:
            f.write(f"vt {vt[0]:.4f} {vt[1]:.4f}\n")
        for vn in normals:
            f.write(f"vn {vn[0]:.4f} {vn[1]:.4f} {vn[2]:.4f}\n")
        for fc in faces:
            f.write(f"f {fc[0]}/{fc[0]}/{fc[0]} {fc[1]}/{fc[1]}/{fc[1]} {fc[2]}/{fc[2]}/{fc[2]}\n")
    print(f"Generated {filename}: {len(verts)} verts, {len(faces)} faces")

generate_armco_guardrail('assets/models/armco_barrier.obj')
generate_tire_mesh('assets/models/single_tire.obj', stack_count=1)
generate_tire_mesh('assets/models/tire_stack.obj', stack_count=3)
