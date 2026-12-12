"""Architectural finish layer; authored USD geometry, never image retouching.
Original colliders remain authoritative. Decorative meshes fit wall/column envelopes.
"""
from pathlib import Path
import json, hashlib
import numpy as np
from PIL import Image, ImageFilter
from pxr import UsdGeom, UsdShade, UsdLux, Gf, Sdf
W=Path(__file__).resolve().parent
T=W/'assets/photoreal_pbr_v1'

def apply(stage,boxes):
    root='/World/envs/env_0';base=root+'/architecture'
    UsdGeom.Xform.Define(stage,base)
    def material(name,color,rough=.65,metal=0,texture=None,emission=None):
        m=UsdShade.Material.Define(stage,base+'/Looks/'+name)
        s=UsdShade.Shader.Define(stage,str(m.GetPath())+'/Surface');s.CreateIdAttr('UsdPreviewSurface')
        s.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        s.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(rough)
        s.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(metal)
        if emission:s.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emission))
        if texture:
            uv=UsdShade.Shader.Define(stage,str(m.GetPath())+'/UV');uv.CreateIdAttr('UsdPrimvarReader_float2')
            uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st')
            for channel,output in [('diff','diffuseColor'),('nor_gl','normal'),('rough','roughness')]:
                tx=UsdShade.Shader.Define(stage,str(m.GetPath())+'/'+channel);tx.CreateIdAttr('UsdUVTexture')
                texture_path=(Path(__file__).parent/'assets/courtyard_pbr'/('red_brick' if texture=='brick' else 'red_brick_pavers')/(channel+'.jpg')) if texture in ['brick','pavers'] else T/({'plaster':'painted_plaster_wall','mineral':'painted_plaster_wall','terrazzo':'floor_tiles_08'}[texture]+'_'+channel+'_2k.jpg')
                tx.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(str(texture_path))
                tx.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(),'result')
                for axis in ['S','T']:tx.CreateInput('wrap'+axis,Sdf.ValueTypeNames.Token).Set('repeat')
                tx.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB' if channel=='diff' else 'raw')
                if channel=='diff':
                    scale=(1.,1.,1.,1) if texture in ['terrazzo','brick','pavers'] else (.30,.30,.30,1)
                    bias=(0,0,0,0) if texture in ['terrazzo','brick','pavers'] else (.48,.46,.42,0)
                    tx.CreateInput('scale',Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*scale))
                    tx.CreateInput('bias',Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*bias))
                if channel=='rough' and texture=='terrazzo':
                    tx.CreateInput('scale',Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(1.,1.,1.,1))
                if channel=='nor_gl':
                    tx.CreateInput('scale',Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(.7,.7,2,1))
                    tx.CreateInput('bias',Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-.35,-.35,-1,0))
                tx.CreateOutput('rgb',Sdf.ValueTypeNames.Float3);tx.CreateOutput('r',Sdf.ValueTypeNames.Float)
                s.CreateInput(output,Sdf.ValueTypeNames.Color3f if channel=='diff' else (Sdf.ValueTypeNames.Float if channel=='rough' else Sdf.ValueTypeNames.Normal3f)).ConnectToSource(tx.ConnectableAPI(),'r' if channel=='rough' else 'rgb')
        m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(),'surface');return m
    plaster=material('warm_painted_plaster',(.5,.49,.45),.9,texture='plaster')
    mineral=material('mineral_column',(.35,.34,.30),.8,texture='mineral')
    floor=material('fine_aggregate_terrazzo',(.4,.38,.32),.48,texture='terrazzo')
    # Native OmniPBR provides explicit color correction and roughness blending;
    # keep photographed aggregate detail while matching the reference's beige finish.
    floor=UsdShade.Material.Define(stage,base+'/Looks/reference_terrazzo')
    fs=UsdShade.Shader.Define(stage,str(floor.GetPath())+'/Shader')
    fs.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    fs.SetSourceAsset(Sdf.AssetPath('OmniPBR.mdl'),'mdl')
    fs.SetSourceAssetSubIdentifier('OmniPBR','mdl')
    for key,channel in [('diffuse_texture','diff'),('normalmap_texture','nor_gl'),('reflectionroughness_texture','rough')]:
        inp=fs.CreateInput(key,Sdf.ValueTypeNames.Asset);inp.Set(str(T/f'terrazzo_tiles_{channel}_2k.jpg'))
        inp.GetAttr().SetMetadata('colorSpace','sRGB' if channel=='diff' else 'raw')
    for key,value in [('albedo_desaturation',.95),('albedo_brightness',2.),('albedo_add',.08),('reflection_roughness_constant',.7),('reflection_roughness_texture_influence',.25),('bump_factor',.25)]:
        fs.CreateInput(key,Sdf.ValueTypeNames.Float).Set(value)
    fs.CreateInput('diffuse_tint',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(1.,.95,.86))
    fs.CreateInput('diffuse_color_constant',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.55,.53,.48))
    fs.CreateOutput('out',Sdf.ValueTypeNames.Token)
    floor.CreateSurfaceOutput('mdl').ConnectToSource(fs.ConnectableAPI(),'out')
    sage=material('washable_lower_wall',(.44,.48,.46),.5)
    trim=material('anodized_aluminium',(.32,.35,.34),.32,.75)
    dark=material('dark_joint',(.055,.063,.061),.85)
    base_mat=material('basalt_skirting',(.15,.17,.16),.62)
    white=material('fixture_housing',(.61,.63,.60),.5)
    lamp=material('opal_diffuser',(.8,.77,.65),.32,emission=(3.5,3.2,2.6))
    blue=material('blue_notice',(.07,.14,.18),.65)
    def mesh(name,size,pos,mat,bevel=0):
        # Chamfered vertical prism, explicit face-varying normals and metric UVs.
        name=name.replace('-', 'minus')
        x,y,z=np.asarray(size)/2;b=min(bevel,x*.4,y*.4)
        poly=[(-x+b,-y),(x-b,-y),(x,-y+b),(x,y-b),(x-b,y),(-x+b,y),(-x,y-b),(-x,-y+b)] if b else [(-x,-y),(x,-y),(x,y),(-x,y)]
        n=len(poly);v=np.array([(a,c,h) for h in [-z,z] for a,c in poly])+np.array(pos)
        faces=[list(reversed(range(n))),list(range(n,2*n))]+[[i,(i+1)%n,(i+1)%n+n,i+n] for i in range(n)]
        g=UsdGeom.Mesh.Define(stage,base+'/'+name);g.CreatePointsAttr(v.tolist());g.CreateFaceVertexCountsAttr([len(f) for f in faces]);g.CreateFaceVertexIndicesAttr([i for f in faces for i in f]);g.CreateSubdivisionSchemeAttr('none')
        norms=[];uvs=[]
        for face in faces:
            pts=v[face];normal=np.cross(pts[1]-pts[0],pts[2]-pts[0]);normal/=np.linalg.norm(normal)
            norms.extend([normal.tolist()]*len(face));axis=int(np.argmax(np.abs(normal)))
            axes=[j for j in range(3) if j!=axis];uvs.extend((pts[:,axes]/2.).tolist())
        g.CreateNormalsAttr(norms);g.SetNormalsInterpolation('faceVarying')
        UsdGeom.PrimvarsAPI(g).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,'faceVarying').Set(uvs)
        UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(mat)
        return g
    def hide_original(name):
        p=stage.GetPrimAtPath(root+'/'+name)
        if p.IsValid():UsdGeom.Imageable(p).GetVisibilityAttr().Set('invisible')
    hidden=[];lows=[]
    brick=material('fired_brick_masonry',(.45,.18,.10),.85,texture='brick') if any(b.get('finish')=='brick' for b in boxes) else plaster
    pavers=material('courtyard_brick_pavers',(.4,.22,.16),.8,texture='pavers') if any(b.get('finish')=='pavers' for b in boxes) else floor
    vinyl=material('matte_sage_vinyl',(.30,.34,.32),.78) if any(b.get('finish')=='vinyl' for b in boxes) else floor
    mats={'vinyl':vinyl,'brick':brick,'pavers':pavers,'floor':floor,'wall':plaster,'column':plaster,'plinth':base_mat,'trim':trim,'lamp':lamp}
    for spec in boxes:
        if spec.get('finish') not in mats:continue
        name=spec['name'];hide_original(name)
        g=mesh(name,spec['size'],spec['pos'],mats[spec['finish']],spec.get('bevel',0))
        if spec['finish'] in ['brick','pavers']:
            st=UsdGeom.PrimvarsAPI(g).GetPrimvar('st');factor=2/(1.4 if spec['finish']=='brick' else 1.8);st.Set([(float(v[0])*factor,float(v[1])*factor)for v in st.Get()])
        if spec.get('cutaway'):hidden.append(base+'/'+name)
        if spec.get('cutaway_height'):
            sz=list(spec['size']);pos=list(spec['pos']);sz[2]=spec['cutaway_height'];pos[2]=sz[2]/2;g=mesh('diagnostic_low_'+name,sz,pos,mats[spec['finish']],.006);g.GetVisibilityAttr().Set('invisible');lows.append(str(g.GetPath()))
    return {'revision':'r3_native_photoreal','cutaway_hidden':hidden,'cutaway_low':lows,'materials':str(T/'provenance.json')}
