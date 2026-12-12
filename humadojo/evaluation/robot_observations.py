"""Private robot-sensor visibility evidence. Never supplied as policy observations.
Each accepted feature has a saved, unmodified RGB and synchronized depth frame.
Geometry determines visibility only; it never creates an image or infers that
an unseen label was read. The executor calls capture after rendering, not from
an unsynchronized physics callback.
"""
from pathlib import Path
import json,hashlib
import numpy as np
from measurements import rotation,BindingError

def visible_patch(points,normal,camera_position,camera_rotation,K,rgb,depth,min_pixels=12,depth_tolerance=.012):
 p=np.asarray(points);c=np.asarray(camera_position);R=np.asarray(camera_rotation)
 if len(p)<3 or np.dot(normal,c-p.mean(0))<=0:return False
 local=(p-c)@R
 if np.any(local[:,2]<=.03):return False
 uv=(local@np.asarray(K).T);uv=uv[:,:2]/uv[:,2,None]
 h,w=depth.shape
 if np.any(uv[:,0]<1)or np.any(uv[:,0]>=w-1)or np.any(uv[:,1]<1)or np.any(uv[:,1]>=h-1):return False
 if min(np.ptp(uv,axis=0))<min_pixels:return False
 xy=np.rint(uv).astype(int);d=depth[xy[:,1],xy[:,0]]
 if not np.isfinite(d).all()or np.any(abs(d-local[:,2])>depth_tolerance):return False
 lo=np.floor(uv.min(0)).astype(int);hi=np.ceil(uv.max(0)).astype(int)
 pixels=np.asarray(rgb[lo[1]:hi[1]+1,lo[0]:hi[0]+1,:3],float)
 # Black/overexposed/uniform crops are not readable evidence.
 return bool(pixels.size and np.quantile(pixels,.95)-np.quantile(pixels,.05)>=12 and 5<pixels.mean()<250)

class RobotObservationRecorder:
 def __init__(self,env,out,features):
  self.env=env;self.camera=env.scene['robot_camera'];self.out=Path(out);self.out.mkdir(parents=True,exist_ok=True);self.features=features;self.evidence={};self.receipts={};self.last_t=None
  path=self.camera.cfg.prim_path
  if not self.camera.cfg.update_latest_camera_pose:raise BindingError('Robot camera pose updates must be enabled for synchronized evidence')
  if '/robot/'not in path or 'rgb'not in self.camera.cfg.data_types or 'distance_to_image_plane'not in self.camera.cfg.data_types:raise BindingError('A real robot-mounted RGB + synchronized depth sensor is required')
 def capture(self,t):
  if self.last_t is not None and t<=self.last_t:raise BindingError('Repeated or reversed observation timestamp')
  self.last_t=t
  self.env.sim.render();self.camera.update(self.env.step_dt,force_recompute=True)
  d=self.camera.data;rgb=d.output['rgb'][0].cpu().numpy()[...,:3];depth=d.output['distance_to_image_plane'][0].cpu().numpy().squeeze();p=d.pos_w[0].cpu().numpy();q=d.quat_w_ros[0].cpu().numpy();K=d.intrinsic_matrices[0].cpu().numpy()
  if depth.shape!=rgb.shape[:2]or not np.isfinite(K).all():raise BindingError('RGB/depth/intrinsics mismatch')
  accepted=[]
  for key,provider in self.features.items():
   if self.evidence.get(key):continue
   # A feature may require several independent visible patches, e.g. all3pins.
   patches=provider()
   if patches and all(visible_patch(x['points'],x['normal'],p,rotation(q),K,rgb,depth,x.get('min_pixels',12),x.get('depth_tolerance',.012))for x in patches):accepted.append(key)
  if accepted:
   from PIL import Image
   stem='robot_frame_'+format(t,'.6f');image=self.out/(stem+'.png');record=self.out/(stem+'.npz')
   Image.fromarray(rgb.astype(np.uint8)).save(image);np.savez_compressed(record,depth=depth,position=p,quaternion_ros=q,intrinsics=K)
   receipt=dict(t=t,sensor_prim=self.camera.cfg.prim_path,rgb=str(image),rgb_sha256=hashlib.sha256(image.read_bytes()).hexdigest(),depth_pose=str(record),depth_pose_sha256=hashlib.sha256(record.read_bytes()).hexdigest(),features=accepted)
   for key in accepted:self.evidence[key]=True;self.receipts[key]=receipt
   (self.out/(stem+'.json')).write_text(json.dumps(receipt,indent=2))
  return accepted

def planar_grid(corners,normal,min_pixels=12):
 c=np.asarray(corners);points=np.array([(1-u)*(1-v)*c[0]+u*(1-v)*c[1]+u*v*c[2]+(1-u)*v*c[3]for u in np.linspace(0,1,5)for v in np.linspace(0,1,5)])
 return dict(points=points,normal=np.asarray(normal),min_pixels=min_pixels)
