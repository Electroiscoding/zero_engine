import struct, json, os

def parse_glb(glb_path):
    with open(glb_path, 'rb') as f:
        magic, version, total_len = struct.unpack('<4sII', f.read(12))
        assert magic == b'glTF'
        chunk_len, chunk_type = struct.unpack('<II', f.read(8))
        assert chunk_type == 0x4E4F534A # JSON
        json_data = json.loads(f.read(chunk_len).decode('utf-8'))
        
        # Read BIN chunk
        chunk_len2, chunk_type2 = struct.unpack('<II', f.read(8))
        assert chunk_type2 == 0x004E4942 # BIN
        bin_data = f.read(chunk_len2)
        return json_data, bin_data

data, binary = parse_glb('assets/models/raw_glb/pine_tree.glb')
print('Pine tree JSON buffers:', len(data['buffers']), 'bin len:', len(binary))
print('Accessors:', len(data['accessors']), 'bufferViews:', len(data['bufferViews']))
