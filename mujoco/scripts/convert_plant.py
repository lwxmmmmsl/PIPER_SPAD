"""Convert glTF scene nodes to textured MuJoCo parts and matching collision OBJ."""
from pathlib import Path
import hashlib,json,numpy as np,trimesh
from PIL import Image
from measurement_config import config_args
config_path,cfg=config_args()
ROOT=Path(__file__).resolve().parents[2];out=ROOT/'mujoco/models/plant';out.mkdir(parents=True,exist_ok=True)
source=Path(cfg['plant'].get('source',str(ROOT.parent/'widowx_codex/assets/tomato_plant.glb')))
if not source.is_absolute():source=ROOT/source
scene=trimesh.load(source,force='scene');parts=[];all_vertices=[];offset=0

def write_obj(path,v,u=None):
 with path.open('w') as f:
  for point in v.reshape(-1,3):f.write('v '+' '.join(map(str,point))+'\n')
  if u is not None:
   for point in u.reshape(-1,2):f.write('vt '+' '.join(map(str,point))+'\n')
  for i in range(len(v)):
   f.write('f '+' '.join(f'{j}/{j}' if u is not None else str(j) for j in range(i*3+1,i*3+4))+'\n')

def split(a):
 ab=(a[:,0]+a[:,1])/2;bc=(a[:,1]+a[:,2])/2;ca=(a[:,2]+a[:,0])/2
 return np.concatenate([np.stack([a[:,0],ab,ca],1),np.stack([ab,a[:,1],bc],1),np.stack([ca,bc,a[:,2]],1),np.stack([ab,bc,ca],1)])

for idx,node in enumerate(scene.graph.nodes_geometry):
 transform,name=scene.graph[node];m=scene.geometry[name].copy();m.apply_transform(transform)
 material=m.visual.material;image=getattr(material,'baseColorTexture',None)
 if image is None:image=Image.new('RGBA',(2,2),(255,255,255,255))
 tex=np.array(image.convert('RGBA'));factor=getattr(material,'baseColorFactor',None)
 if factor is not None:tex=np.clip(tex.astype(float)*np.asarray(factor)/255.0,0,255).astype(np.uint8)
 uv=getattr(m.visual,'uv',None)
 if uv is None:uv=np.zeros((len(m.vertices),2))
 v=m.vertices[m.faces];u=np.asarray(uv)[m.faces]
 alpha_mode=getattr(material,'alphaMode',None)
 # Opaque materials ignore alpha. RGB-only MASK textures have no transparency to cut.
 clipped=alpha_mode!='OPAQUE' and np.any(tex[:,:,3]<255)
 if clipped:
  for _ in range(2):v=split(v);u=split(u)
  cent=u.mean(1);x=np.clip((cent[:,0]*tex.shape[1]).astype(int),0,tex.shape[1]-1);y=np.clip(((1-cent[:,1])*tex.shape[0]).astype(int),0,tex.shape[0]-1)
  cutoff=getattr(material,'alphaCutoff',None);cutoff=.5 if cutoff is None else cutoff
  keep=tex[y,x,3]>=cutoff*255;v=v[keep];u=u[keep]
 v=v[:,:,[0,2,1]]*np.array([1,-1,1])*cfg['plant']['scale']
 area=np.linalg.norm(np.cross(v[:,1]-v[:,0],v[:,2]-v[:,0]),axis=1);keep=area>1e-12;v=v[keep];u=u[keep]
 mesh=f'part_{idx}.obj';texture=f'part_{idx}.png';write_obj(out/mesh,v,u);Image.fromarray(tex[:,:,:3]).save(out/texture)
 parts.append({'node':node,'mesh':mesh,'texture':texture,'triangles':len(v),'alpha_clipped':bool(clipped),'source_texture_mode':image.mode})
 all_vertices.append(v)
v=np.concatenate(all_vertices);write_obj(out/'plant.obj',v)
inputs=[source]
if source.suffix.lower()=='.gltf':
 data=json.loads(source.read_text())
 for entry in data.get('buffers',[])+data.get('images',[]):
  uri=entry.get('uri','')
  if uri and not uri.startswith('data:'):
   from urllib.parse import unquote
   inputs.append(source.parent/unquote(uri))
manifest={'source':str(source.resolve()),'source_hashes':{str(p.resolve()):hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs},'scale':cfg['plant']['scale'],'triangles':len(v),'parts':parts,'bounds_z_up_m':[v.reshape(-1,3).min(0).tolist(),v.reshape(-1,3).max(0).tolist()]}
(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');print(json.dumps(manifest,indent=2))
