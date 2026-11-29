import numpy as np
import struct
import os

def write_tga_24(filename, width, height, rgb_data):
    header = bytearray(18)
    header[2] = 2  # Uncompressed RGB
    header[12] = width & 0xFF
    header[13] = (width >> 8) & 0xFF
    header[14] = height & 0xFF
    header[15] = (height >> 8) & 0xFF
    header[16] = 24 # 24 bpp
    header[17] = 0x20 # Top-to-bottom orientation
    
    # RGB to BGR
    bgr = np.empty_like(rgb_data)
    bgr[..., 0] = rgb_data[..., 2]
    bgr[..., 1] = rgb_data[..., 1]
    bgr[..., 2] = rgb_data[..., 0]
    
    with open(filename, 'wb') as f:
        f.write(header)
        f.write(bgr.tobytes())
    print(f"Wrote {filename} ({width}x{height}, {os.path.getsize(filename)/1024/1024:.2f} MB)")

def generate_photorealistic_asphalt(width=2048, height=2048):
    np.random.seed(42)
    print(f"Synthesizing {width}x{height} Photorealistic Asphalt PBR Texture Set...")
    
    # 1. Base bitumen substrate noise
    x = np.linspace(0, 32 * np.pi, width, endpoint=False)
    y = np.linspace(0, 32 * np.pi, height, endpoint=False)
    xx, yy = np.meshgrid(x, y)
    
    # High frequency fractal aggregate pebbles
    base_grit = np.random.uniform(0.70, 1.30, (height, width)).astype(np.float32)
    pebbles = np.zeros((height, width), dtype=np.float32)
    
    for scale, weight in [(64, 0.5), (128, 0.3), (256, 0.2)]:
        grid = np.random.normal(0.0, 1.0, (scale, scale)).astype(np.float32)
        from scipy.ndimage import zoom
        upscaled = zoom(grid, width / scale, order=1)[:height, :width]
        pebbles += upscaled * weight
        
    pebbles = (pebbles - pebbles.min()) / (pebbles.max() - pebbles.min())
    
    # 2. Albedo Map: Rich dark-grey bitumen with multi-tonal aggregate stones
    albedo = np.zeros((height, width, 3), dtype=np.uint8)
    # Bitumen binder base tone: RGB ~ (34, 35, 38)
    # Aggregate stones: RGB ~ (55, 58, 65) to (75, 78, 85) with warm quartz flecks
    stone_mask = (pebbles > 0.58).astype(np.float32)
    fleck_mask = (pebbles > 0.78).astype(np.float32)
    
    r = 34 + pebbles * 28 + fleck_mask * 15
    g = 35 + pebbles * 29 + fleck_mask * 14
    b = 38 + pebbles * 32 + fleck_mask * 10
    
    albedo[..., 0] = np.clip(r, 0, 255).astype(np.uint8)
    albedo[..., 1] = np.clip(g, 0, 255).astype(np.uint8)
    albedo[..., 2] = np.clip(b, 0, 255).astype(np.uint8)
    
    # 3. Normal Map: Tangent-space Sobel derivation from elevation heightfield
    heightmap = pebbles * 0.7 + base_grit * 0.3
    from scipy.ndimage import sobel
    dx = sobel(heightmap, axis=1) * 2.5
    dy = sobel(heightmap, axis=0) * 2.5
    dz = np.ones_like(dx) * 1.5
    
    norm = np.sqrt(dx*dx + dy*dy + dz*dz)
    nx = (dx / norm) * 0.5 + 0.5
    ny = (-dy / norm) * 0.5 + 0.5 # OpenGL standard green-up
    nz = (dz / norm) * 0.5 + 0.5
    
    normal = np.zeros((height, width, 3), dtype=np.uint8)
    normal[..., 0] = np.clip(nx * 255, 0, 255).astype(np.uint8)
    normal[..., 1] = np.clip(ny * 255, 0, 255).astype(np.uint8)
    normal[..., 2] = np.clip(nz * 255, 0, 255).astype(np.uint8)
    
    # 4. Roughness Map: Low roughness on polished stone tops, high roughness in bitumen crevices
    roughness = np.zeros((height, width, 3), dtype=np.uint8)
    r_val = 0.88 - pebbles * 0.35 # Valleys: ~0.88, Stone crowns: ~0.53
    r_u8 = np.clip(r_val * 255, 0, 255).astype(np.uint8)
    roughness[..., 0] = r_u8
    roughness[..., 1] = r_u8
    roughness[..., 2] = r_u8
    
    write_tga_24("assets/textures/asphalt_pbr_albedo.tga", width, height, albedo)
    write_tga_24("assets/textures/asphalt_pbr_normal.tga", width, height, normal)
    write_tga_24("assets/textures/asphalt_pbr_roughness.tga", width, height, roughness)

if __name__ == "__main__":
    generate_photorealistic_asphalt()
