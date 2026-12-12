"""U04 observations from PhysX rigid contacts and native deformable tensors.

Rigid support uses measured contact impulses. Cloth contact/penetration uses
native nodes and collision hulls (3 mm contact envelope, 2 mm penetration).
The latter is a geometric measurement, not a deformable contact-force sensor.
No policy actions or success labels enter this reader; it never writes states.
"""
import json
import numpy as np
from scipy.spatial import ConvexHull
from measurements import BindingError, rotation, inside
from world import World
from native_assembly_math import JointMeter
from soft_geometry import MouthTraversal, validate_mesh
from u04_drum_geometry import whole_drum_inside


def array(x):
    return x.detach().cpu().numpy() if hasattr(x, 'detach') else np.asarray(x)


class RigidContacts:
    """GPU tensor contact patches converted to the shared contact record format."""
    def __init__(self, env):
        from pxr import UsdPhysics
        import omni.physics.tensors as tensors
        self.dt=env.physics_dt
        self.tensor=tensors.create_simulation_view('torch')
        self.tensor.set_subspace_roots('/')
        bodies=[];static=[]
        for p in env.sim.stage.Traverse():
            path=str(p.GetPath())
            if path.startswith('/World/U04_'):continue
            if p.HasAPI(UsdPhysics.RigidBodyAPI):bodies.append(path)
            elif p.HasAPI(UsdPhysics.CollisionAPI) and p.GetAttribute('physics:collisionEnabled').Get() is not False:
                parent=p.GetParent()
                while parent.IsValid() and not parent.HasAPI(UsdPhysics.RigidBodyAPI):parent=parent.GetParent()
                if not parent.IsValid():static.append(path)
        self.sensors=[p for p in bodies if '/laptop/' in p or p.endswith(('left_ankle_roll_link','right_ankle_roll_link'))]
        self.filters=[p for p in bodies+static if p not in self.sensors]
        if len(self.sensors)!=4:raise BindingError('U04 needs laptop base/lid and both foot contact sensors')
        self.view=self.tensor.create_rigid_contact_view(self.sensors,filter_patterns=[self.filters for _ in self.sensors],max_contact_data_count=16384)
        if self.view.sensor_count!=4 or self.view.filter_count!=len(self.filters):raise BindingError('U04 contact binding cardinality mismatch')
        self.positive_support=False
    def take(self):
        forces,points,normals,distances,counts,starts=[array(v) for v in self.view.get_contact_data(self.dt)]
        if not all(np.isfinite(v).all() for v in [forces,points,normals,distances]):raise BindingError('Nonfinite rigid contact buffers')
        rows=[]
        for i,j in np.argwhere(counts>0):
            start=int(starts[i,j]);count=int(counts[i,j])
            if start+count>len(forces):raise BindingError('Rigid contact buffer overflow')
            for k in range(start,start+count):
                rows.append(dict(collider0=self.sensors[i],collider1=self.filters[j],impulse=(float(forces[k,0])*normals[k]*self.dt).tolist(),position=points[k].tolist(),separation=float(distances[k,0])))
        if any('/laptop/' in r['collider0'] and '/desk/' in r['collider1'] and np.linalg.norm(r['impulse'])/self.dt>.05 for r in rows):self.positive_support=True
        return rows


class ColliderHull:
    """One convex collision primitive in its rigid body's coordinates."""
    def __init__(self, points, body, body_index):
        self.points=np.asarray(points);self.planes=ConvexHull(self.points).equations
        self.body=body;self.index=body_index
    def local(self, points):
        s=array(self.body.data.body_state_w)[0,self.index]
        return (points-s[:3])@rotation(s[3:7])
    def touches(self, points, margin=.003):
        p=self.local(points)
        mask=np.all(p>=self.points.min(0)-margin,axis=1)&np.all(p<=self.points.max(0)+margin,axis=1)
        return bool(mask.any() and np.any(np.max(p[mask]@self.planes[:,:3].T+self.planes[:,3],axis=1)<=margin))
    def penetrates(self, points, faces, depth=.002):
        state=array(self.body.data.body_state_w)[0,self.index]
        lo=self.points.min(0);hi=self.points.max(0)
        center=(lo+hi)/2;radius=np.linalg.norm(hi-lo)/2
        world_center=rotation(state[3:7])@center+state[:3]
        if np.any(points.max(0)<world_center-radius) or np.any(points.min(0)>world_center+radius):return False
        p=self.local(points);tri=p[faces]
        lo=self.points.min(0);hi=self.points.max(0)
        candidates=np.all(tri.max(1)>lo+depth,axis=1)&np.all(tri.min(1)<hi-depth,axis=1)
        # Clip candidate triangles against the shrunken solid. This also catches
        # a face crossing a collider when all three nodes are outside it.
        for polygon in tri[candidates]:
            for plane in self.planes:
                d=polygon@plane[:3]+plane[3]+depth
                if np.all(d>0):polygon=np.empty((0,3));break
                if np.all(d<=0):continue
                output=[]
                for a,b,da,db in zip(polygon,np.roll(polygon,-1,axis=0),d,np.roll(d,-1)):
                    if da<=0:output.append(a)
                    if (da<=0)!=(db<=0):output.append(a+(b-a)*(da/(da-db)))
                polygon=np.asarray(output)
            if len(polygon):return True
        return False


def collision_hulls(env, obj, body_filter=None):
    from pxr import Usd, UsdGeom, UsdPhysics, Gf
    xf=UsdGeom.XformCache();result=[]
    prefix=obj.cfg.prim_path.replace('env_.*','env_0').rstrip('/')
    for p in env.sim.stage.Traverse():
        path=str(p.GetPath())
        if not (path==prefix or path.startswith(prefix+'/')) or not p.HasAPI(UsdPhysics.CollisionAPI) or p.GetAttribute('physics:collisionEnabled').Get() is False:continue
        body=p
        while body.IsValid() and not body.HasAPI(UsdPhysics.RigidBodyAPI):body=body.GetParent()
        if not body.IsValid() or body.GetName() not in obj.body_names:continue
        if body_filter and not body_filter(body.GetName()):continue
        X=xf.GetLocalToWorldTransform(p)*xf.GetLocalToWorldTransform(body).GetInverse()
        if p.IsA(UsdGeom.Mesh):points=np.asarray(UsdGeom.Mesh(p).GetPointsAttr().Get())
        elif p.IsA(UsdGeom.Cube):
            half=float(UsdGeom.Cube(p).GetSizeAttr().Get())/2
            points=np.array([[x,y,z] for x in [-half,half] for y in [-half,half] for z in [-half,half]])
        elif p.IsA(UsdGeom.Cylinder):
            shape=UsdGeom.Cylinder(p);r=shape.GetRadiusAttr().Get();h=shape.GetHeightAttr().Get()/2;axis='XYZ'.index(shape.GetAxisAttr().Get());others=[i for i in range(3) if i!=axis]
            points=[]
            for z in [-h,h]:
                for a in np.linspace(0,2*np.pi,64,endpoint=False):
                    q=np.zeros(3);q[axis]=z;q[others]=[r*np.cos(a),r*np.sin(a)];points.append(q)
        else:
            # Conservatively bound the occasional capsule/sphere used in hands.
            box=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render','proxy']).ComputeUntransformedBound(p).ComputeAlignedRange()
            points=[box.GetCorner(k) for k in range(8)]
        points=np.array([X.Transform(Gf.Vec3d(*map(float,q))) for q in points])
        if len(points)>=4:result.append(ColliderHull(points,obj,obj.body_names.index(body.GetName())))
    return result


class ClothHistory:
    def __init__(self, positions, mattress_top):
        self.initial=np.array(positions,copy=True);self.top=mattress_top
        self.started_on_bed=bool(np.quantile(positions[:,2],.05)<mattress_top+.04)
        self.taken=False;self.continuous=False;self.gap_origin=None
    def update(self, positions, hand_contact, in_drum):
        center=positions.mean(0)
        displaced=float(np.linalg.norm(positions-self.initial,axis=1).max())>.03
        lifted=float(np.quantile(positions[:,2],.05))>self.top+.025
        if not self.taken and self.started_on_bed and hand_contact and displaced and lifted:
            self.taken=True;self.continuous=True
        if self.taken:
            if hand_contact or in_drum:self.gap_origin=None
            elif self.gap_origin is None:self.gap_origin=center.copy()
            elif np.linalg.norm(center-self.gap_origin)>.02:self.continuous=False
        return self.taken,self.continuous


class U04NativeReader:
    def __init__(self,env,spec,assets,garments):
        self.env=env;self.assets=assets;self.w=World(env,spec);self.garments=garments
        self.contacts=RigidContacts(env);self.robot=env.scene['robot'];self.laptop=env.scene['laptop']
        self.hands=collision_hulls(env,self.robot,lambda n:'dex1' in n or 'wrist' in n)
        if not self.hands:raise BindingError('Missing native hand collision geometry')
        self.geometry=json.loads((assets/'u04_drum_geometry.json').read_text())
        self.drum=env.scene['washer_u04_Washer_drum'];self.tray=env.scene['wardrobe_u04_tray']
        self.tray_hulls=collision_hulls(env,self.tray)
        self.cloth_obstacles={}
        for name in ['washer_u04_Washer_drum','washer_u04_Washer_door','washer_u04_Washer_body']:
            self.cloth_obstacles[name]=collision_hulls(env,env.scene[name])
        metadata=json.loads((assets/'u04_assemblies.json').read_text());self.groups={}
        for name in ['wardrobe_u04','washer_u04']:
            data=metadata[name];keys=list(data['bodies']);ids={k:i for i,k in enumerate(keys)}
            joints={n:{**j,'i0':ids[j['body0']],'i1':ids[j['body1']]} for n,j in data['joints'].items()}
            self.groups[name]=([env.scene[name+'_'+k.replace('/','_').strip('_')] for k in keys],JointMeter(joints,np.array([data['bodies'][k]['COM'] for k in keys])))
        self.sweeps={};self.histories={};self.original_faces={};self.previous_t=None
        self.desk_seen=False;self.laptop_carried=False;self.laptop_placed=False;self.transport_gap=None
        self.initial_laptop=self.w.state('laptop').copy();self.original_adapters=dict(garments.adapters)
        self.surface_writes=[];self.wrapped=[]
        for name,a in garments.adapters.items():
            self.original_faces[name]=a.faces.copy()
            for method in ['set_state','reset']:
                old=getattr(a,method)
                def watch(*args,_old=old,_name=name,_method=method,**kw):
                    self.surface_writes.append((_name,_method));return _old(*args,**kw)
                setattr(a,method,watch);self.wrapped.append((a,method,old))
    def joint_values(self):
        values={}
        for name,(bodies,meter) in self.groups.items():
            values[name]=meter.measure(np.array([array(b.data.root_state_w)[0] for b in bodies]))
        return values
    def __call__(self,t,rows):
        if self.previous_t is not None and not (0<t-self.previous_t<=self.env.physics_dt*1.01):raise BindingError('Missing U04 physics samples')
        self.previous_t=t;w=self.w;w.update(t,rows);values=w.common();joint=self.joint_values()
        def closed(group,names):return bool(all(abs(group[n]['q'])<=np.deg2rad(5) and group[n]['pivot_error_m']<.003 for n in names))
        cabinet_closed=closed(joint['wardrobe_u04'],['door_left_hinge','door_right_hinge']);washer_closed=closed(joint['washer_u04'],['door_hinge'])
        door_open=abs(joint['washer_u04']['door_hinge']['q'])>np.deg2rad(35)
        # Derive the target footprint from the actual tray collision geometry.
        tray_state=array(self.tray.data.root_state_w)[0];local=(w.points('laptop')-tray_state[:3])@rotation(tray_state[3:7])
        tray_points=np.concatenate([h.points for h in self.tray_hulls]);lo=tray_points.min(0);hi=tray_points.max(0)
        target=inside(local[:,:2],lo[:2],hi[:2],.002) and local[:,2].min()>=hi[2]-.004 and local[:,2].max()<hi[2]+.15
        support=w.objcontact('laptop','/tray/',True);desk=w.objcontact('laptop','/desk/',True);hand=w.hand_contact('laptop');contact=w.robot_contact('laptop');state=w.state('laptop')
        self.desk_seen|=desk>.05
        if self.desk_seen and hand>.05 and desk<.05 and state[2]>self.initial_laptop[2]+.02:self.laptop_carried=True
        if self.laptop_carried and target and support>.05:self.laptop_placed=True
        if self.laptop_carried and not self.laptop_placed:
            if hand>.05:self.transport_gap=None
            elif self.transport_gap is None:self.transport_gap=state[:3].copy()
            elif np.linalg.norm(state[:3]-self.transport_gap)>.02:self.laptop_carried=False
        values.update(laptop_lid_angle_abs_rad=float(abs(array(self.laptop.data.joint_pos)[0,0])),laptop_original=w.original('laptop'),laptop_on_original_desk=desk>.05,laptop_transported_desk_to_cabinet=self.laptop_placed,laptop_in_target=bool(target),laptop_target_support_N=support,laptop_robot_contact_N=contact,laptop_released=contact<.1 and w.stationary('laptop'),cabinet_door_closed=cabinet_closed,laptop_penetration=any(c['separation']<-.002 for c in w.contacts.pairs('/laptop/','/')),laptop_trapped_object=any(c['separation']<-.001 and 'display_lid' in (c['collider0']+c['collider1']) for c in w.contacts.pairs('/laptop/','/robot/')),washer_door_closed=washer_closed)
        drum=array(self.drum.data.root_state_w)[0];drum_R=rotation(drum[3:7]);all_released=True;stable=True;pinned=bool(self.surface_writes);any_take=False
        for name,a in self.garments.adapters.items():
            state=a.read(sync_visual=False);p,faces=validate_mesh(state['positions'],state['faces']);vel=np.asarray(state['velocities'])
            original=a is self.original_adapters[name] and np.array_equal(faces,self.original_faces[name]) and self.env.sim.stage.GetPrimAtPath(a.path).IsValid()
            if not original:raise BindingError('U04 garment identity/topology changed')
            if vel.shape!=p.shape or not np.isfinite(vel).all():raise BindingError('Invalid garment velocities')
            local=(p-drum[:3])@drum_R
            if name not in self.sweeps:
                g=self.geometry;self.sweeps[name]=MouthTraversal(local,faces,g['mouth_axis'],g['mouth_offset_m'],g['inward_sign'],g['aperture_planes'])
                self.histories[name]=ClothHistory(p,w.bounds('mattress')[1][2])
            crossed=self.sweeps[name].update(local,faces,door_open);contained=whole_drum_inside(local,faces,self.geometry)
            held=any(h.touches(p) for h in self.hands)
            taken,continuous=self.histories[name].update(p,held,contained);any_take|=taken
            door_trapped=any(h.penetrates(p,faces) for h in self.cloth_obstacles['washer_u04_Washer_door'])
            penetrates=door_trapped or any(h.penetrates(p,faces) for key,hs in self.cloth_obstacles.items() if not key.endswith('_door') for h in hs)
            pinned|=bool(state['attachments']);stable&=bool(np.max(np.linalg.norm(vel,axis=1))<.03);all_released&=not held
            for key,value in dict(taken_from_bed_by_hand=taken,continuous_hand_transport=continuous,all_triangles_through_open_drum_mouth=crossed,all_nodes_and_faces_inside_drum=contained,door_trapped=door_trapped,penetrating=penetrates,released=not held,original=original).items():values[name+'_'+key]=bool(value)
        feet=[self.robot.body_names.index(s+'_ankle_roll_link') for s in ['left','right']]
        values.update(first_garment_take=bool(any_take),garments_stable=bool(stable),hands_released=bool(all_released and contact<.1),fabric_deleted_or_pinned=bool(pinned),robot_up_z=float(w.R('robot')[2,2]),foot_speed_max_m_s=float(np.linalg.norm(array(self.robot.data.body_state_w)[0,feet,7:10],axis=1).max()))
        values["laptop_penetrating"] = values["laptop_penetration"]
        values["rigid_contact_positive_control"] = self.contacts.positive_support
        return {key: value.item() if isinstance(value,np.generic) else value for key,value in values.items()}
    def close(self):
        self.w.close()
        for obj,name,old in self.wrapped:setattr(obj,name,old)
