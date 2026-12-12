"""Task-local geometric visibility targets anchored to existing native geometry."""
import json
import numpy as np
from pathlib import Path
from measurements import rotation,BindingError
from robot_observations import planar_grid

def build_features(env,task,assets):
 def state(n,body=None):
  ob=env.scene[n];return (ob.data.root_state_w[0]if body is None else ob.data.body_state_w[0,ob.body_names.index(body)]).cpu().numpy()
 def patch(n,points,normal,body=None,min_pixels=12):
  s=state(n,body);R=rotation(s[3:7]);return planar_grid(np.asarray(points)@R.T+s[:3],R@np.asarray(normal),min_pixels)
 if task=='I04':
  from pxr import UsdGeom
  from measurements import CollisionCloud
  robot_cloud=CollisionCloud(env,'robot')
  def outdoor():
   if robot_cloud.world()[:,0].min()<=4.88:return []
   X=np.array(UsdGeom.Xformable(env.sim.stage.GetPrimAtPath('/World/envs/env_0/reference_flag')).ComputeLocalToWorldTransform(0));local=np.array([[x,0,z]for x,z in [( .02,.33),(.27,.33),(.27,.47),(.02,.47)]])*1.5;world=np.c_[local,np.ones(4)]@X;normal=X[:3,:3].T@np.array([0,1,0]);cam=env.scene['robot_camera'].data.pos_w[0].cpu().numpy()
   if np.dot(normal,cam-world[:,:3].mean(0))<0:normal=-normal
   return [planar_grid(world[:,:3],normal,20)]
  return {'outdoor_flag':outdoor}
 if task=='I03':
  z=.578130149;corners=[[-.07,.045,z],[.07,.045,z],[.07,-.045,z],[-.07,-.045,z]]
  return {'table_'+str(i):(lambda i=i:[patch('table_'+str(i),corners,[0,0,-1],min_pixels=18)])for i in range(3)}
 audit=json.loads((Path(__file__).parent/'native_geometry.json').read_text())
 if task=='I01':
  features={}
  for k,letter in enumerate('abc'):
   data=next(iter(audit['keyhole_panel_'+letter+'_i01_v1']['bodies'].values()))['colliders'];patches=[]
   for col in [6,8,10]:
    b=next(v for n,v in data.items()if n.endswith('/col_'+str(col)));lo=np.array(b['lo']);hi=np.array(b['hi']);x,z=(lo+hi)[[0,2]]/2;y=lo[1]
    # Back of each11mmnative stud head, individually visible; no front image credit.
    patches.append(([[x-.003,y,z-.003],[x+.003,y,z-.003],[x+.003,y,z+.003],[x-.003,y,z+.003]],[0,-1,0]))
   features['panel'+str(k)]=lambda letter=letter,patches=patches:[patch('panel_'+letter,p,n,min_pixels=3)for p,n in patches]
  return features
 if task=='I02':
  features={}
  for side in ['left','right']:
   body='brake_lever_'+side;b=next(b for b in audit['wheelchair']['bodies'].values()if b['name']==body)
   # Largest native collider's actual planar face. Do not project a whole-body
   # box containing empty space or substitute the privately known brake angle.
   boxes=list(b['colliders'].values());box=max(boxes,key=lambda x:np.prod(np.array(x['hi'])-x['lo']));lo=np.array(box['lo']);hi=np.array(box['hi']);ax=int(np.argmin(hi-lo));uv=[i for i in range(3)if i!=ax]
   def provider(body=body,lo=lo,hi=hi,ax=ax,uv=uv):
    s=state('wheelchair',body);R=rotation(s[3:7]);cam=env.scene['robot_camera'].data.pos_w[0].cpu().numpy();direction=R.T@(cam-s[:3]);sign=1 if direction[ax]>0 else-1;normal=np.eye(3)[ax]*sign;points=[]
    for u,v in [(0,0),(1,0),(1,1),(0,1)]:
     p=(lo+hi)/2;p[ax]=hi[ax]if sign>0 else lo[ax];p[uv[0]]=lo[uv[0]]*(1-u)+hi[uv[0]]*u;p[uv[1]]=lo[uv[1]]*(1-v)+hi[uv[1]]*v;points.append(p)
    return [patch('wheelchair',points,normal,body,min_pixels=6)]
   features[side+'_brake']=provider
  return features
 raise BindingError('Visibility feature geometry is not bound for '+task)
