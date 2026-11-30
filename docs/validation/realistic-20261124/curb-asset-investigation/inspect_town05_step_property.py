import struct,pathlib,json
p=pathlib.Path('/home/a/CARLA/0.9.16/CarlaUE4/Content/Carla/Maps/Sublevels/Town05_Opt/T05_Layout.umap');d=p.read_bytes();o=193;names=[]
for i in range(1090):
 n=struct.unpack_from('<i',d,o)[0];o+=4;names.append(d[o:o+n-1].decode());o+=n+4
fname=lambda data,o:names[struct.unpack_from('<i',data,o)[0]]+'_'+str(struct.unpack_from('<i',data,o+4)[0])
exports=[]
for i in range(7128):
 off=102327+i*104
 cl,su,te,outer=struct.unpack_from('<iiii',d,off)
 size,serial=struct.unpack_from('<qq',d,off+28)
 exports.append(dict(index=i+1,name=fname(d,off+16),outer=outer,size=size,start=serial-1044275))
# TotalHeaderSize from package header.
header=struct.unpack_from('<i',d,24)[0]
assert header==1044275,(header,len(d))
e=p.with_suffix('.uexp').read_bytes();pattern=struct.pack('<ii',names.index('CanCharacterStepUpOn'),0);pos=0;rows=[]
while (pos:=e.find(pattern,pos))>=0:
 owner=next(x for x in exports if x['start']<=pos<x['start']+x['size'])
 parent=exports[owner['outer']-1] if owner['outer']>0 else None
 rows.append(dict(property_offset=pos,value=fname(e,pos+33),owner=owner,parent=parent))
 pos+=8
print(json.dumps(rows[:5],indent=2));print('count',len(rows))
pathlib.Path('docs/validation/realistic-20261124/town05-step-property-raw.json').write_text(json.dumps(rows,indent=2)+'\n')
