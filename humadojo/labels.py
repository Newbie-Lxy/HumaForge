"""Physical printed labels authored as USD geometry/materials, never image overlays of answers."""
from pathlib import Path
from pxr import UsdGeom,UsdShade,Gf,Sdf
from PIL import Image,ImageDraw,ImageFont
import numpy as np

def label(stage,path,text,points,assetdir):
 # Printed texture is attached to the real moving body; observations cannot bypass occlusion.
 width_m=np.linalg.norm(np.array(points[1])-points[0]);height_m=np.linalg.norm(np.array(points[3])-points[0]);ratio=width_m/max(height_m,1e-6);width_px=min(2048,max(256,round(256*ratio)));height_px=max(64,round(width_px/ratio))
 name='label_v2_'+''.join(c if c.isalnum() else '_' for c in text)+f'_{width_px}x{height_px}';tex=Path(assetdir)/(name+'.png')
 if not tex.exists():
  im=Image.new('RGB',(width_px,height_px),(232,228,214));dr=ImageDraw.Draw(im);font_size=int(height_px*.68)
  while True:
   font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',max(8,font_size));bb=dr.textbbox((0,0),text,font=font)
   if bb[2]-bb[0]<width_px*.92 or font_size<=8:break
   font_size-=2
  dr.text(((width_px-bb[2]-bb[0])/2,(height_px-bb[3]-bb[1])/2),text,font=font,fill=(28,31,32));im.save(tex)
 m=UsdShade.Material.Define(stage,path+'_mat');sh=UsdShade.Shader.Define(stage,path+'_mat/surface');sh.CreateIdAttr('UsdPreviewSurface');sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.85);uv=UsdShade.Shader.Define(stage,path+'_mat/uv');uv.CreateIdAttr('UsdPrimvarReader_float2');uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st');tx=UsdShade.Shader.Define(stage,path+'_mat/texture');tx.CreateIdAttr('UsdUVTexture');tx.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(str(tex));tx.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB');tx.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(),'result');sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(tx.ConnectableAPI(),'rgb');m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface')
 mesh=UsdGeom.Mesh.Define(stage,path);mesh.CreatePointsAttr(points);mesh.CreateFaceVertexCountsAttr([4]);mesh.CreateFaceVertexIndicesAttr([0,1,2,3]);mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateDoubleSidedAttr(False);UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,'vertex').Set([(0,0),(1,0),(1,1),(0,1)]);UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(m)

def scene_labels(stage,labels,assetdir):
 for i,s in enumerate(labels):
  path='/World/envs/env_0/printed_labels/label_'+str(i)
  if s['kind']=='body_print':
   from pxr import Usd,UsdPhysics
   root=stage.GetPrimAtPath('/World/envs/env_0/'+s['body'])
   bodies=[p for p in Usd.PrimRange(root)if p.HasAPI(UsdPhysics.RigidBodyAPI)]
   if len(bodies)!=1:raise ValueError('Printed body label needs one unambiguous rigid body: '+s['body'])
   label(stage,str(bodies[0].GetPath())+'/benchmark_label_'+s['name'],s['text'],s['points'],assetdir)
   continue
  if s['kind']=='line':
   a=np.array(s['p0']);b=np.array(s['p1']);v=b-a;n=np.array([-v[1],v[0],0]);n=n/max(np.linalg.norm(n),1e-6)*(s.get('width',.018)/2);pts=[(a-n).tolist(),(b-n).tolist(),(b+n).tolist(),(a+n).tolist()]
   mesh=UsdGeom.Mesh.Define(stage,path);mesh.CreatePointsAttr(pts);mesh.CreateFaceVertexCountsAttr([4]);mesh.CreateFaceVertexIndicesAttr([0,1,2,3]);mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateDoubleSidedAttr(True);mesh.CreateNormalsAttr([(0,0,1)]*4);mesh.SetNormalsInterpolation('vertex')
   mat=UsdShade.Material.Define(stage,path+'_line_material');surf=UsdShade.Shader.Define(stage,path+'_line_material/surface');surf.CreateIdAttr('UsdPreviewSurface');surf.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set((.025,.10,.18));surf.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.8);mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat);continue
  x,y,z=s['pos'];w,h=s['size']
  pts=[(x-w/2,y-h/2,z),(x+w/2,y-h/2,z),(x+w/2,y+h/2,z),(x-w/2,y+h/2,z)] if s['kind']=='floor' else [(x,y+w/2,z-h/2),(x,y-w/2,z-h/2),(x,y-w/2,z+h/2),(x,y+w/2,z+h/2)]
  if s['kind']=='wall_north':pts=[(x-w/2,y,z-h/2),(x+w/2,y,z-h/2),(x+w/2,y,z+h/2),(x-w/2,y,z+h/2)]
  label(stage,path,s['text'],pts,assetdir)
