"""Pack the Vesper Ossuary arm mesh into the runtime's joint order."""
from pathlib import Path
import json
import struct
import shutil
import subprocess
import sys

source = Path(sys.argv[1])
output = Path(__file__).resolve().parents[1] / 'assets' / 'hands'
output.mkdir(exist_ok=True, parents=True)
shutil.copyfile(source / 'player/rig.json', output / 'rig.json')
rig = json.loads((output / 'rig.json').read_text())
names = rig['xrJointOrder'] + ['UpperArm', 'Forearm']
order = [name + suffix for suffix in ('.L', '.R') for name in names]
with (source / 'player/arms.glb').open('rb') as f:
    f.seek(12)
    model = json.loads(f.read(struct.unpack('<II', f.read(8))[0]))
    blob = f.read(struct.unpack('<II', f.read(8))[0])

def read(index):
    attr = model['accessors'][index]
    view = model['bufferViews'][attr['bufferView']]
    fmt = '<' + {'VEC3':'3','VEC4':'4','VEC2':'2','SCALAR':'1'}[attr['type']]
    fmt += {5121:'B',5123:'H',5126:'f'}[attr['componentType']]
    start = view.get('byteOffset', 0) + attr.get('byteOffset', 0)
    stride = view.get('byteStride', struct.calcsize(fmt))
    return [struct.unpack_from(fmt,blob,start+i*stride) for i in range(attr['count'])]

prim, = model['meshes'][0]['primitives']
attributes = prim['attributes']
channels = [read(attributes[k]) for k in ('POSITION','NORMAL','TEXCOORD_0','JOINTS_0','WEIGHTS_0')]
faces = read(prim['indices'])
bones = [model['nodes'][i]['name'] for i in model['skins'][0]['joints']]
with (output / 'arms.bin').open('wb') as f:
    f.write(struct.pack('<4sII', b'ABH1', len(channels[0]), len(faces)))
    for p,n,uv,j,w in zip(*channels,strict=True):
        indices = [order.index(bones[k]) if influence else 0 for k,influence in zip(j,w)]
        f.write(struct.pack('<8f4B4f', *p,*n,*uv,*indices,*w))
    for index, in faces:
        f.write(struct.pack('<H',index))
subprocess.run(['ffmpeg','-v','error','-y','-i',str(source / 'textures/player_skin.png'),
                '-pix_fmt','bgr24','-rle','0',str(output / 'skin.tga')],check=True)
