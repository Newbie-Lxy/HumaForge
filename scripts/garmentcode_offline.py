"""Official GarmentCode Cloth + private Warp fork, independent process and files."""
import argparse,json,os,sys,time,traceback,random
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--asset',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--frames',type=int,default=600);a=p.parse_args()
ROOT=Path(__file__).resolve().parents[1];source=ROOT/'third_party/garmentcode';sys.path[:0]=[str(ROOT/'third_party/garment_warp'),str(source)]
a.asset=a.asset.resolve();a.out=a.out.resolve();a.out.mkdir(parents=True,exist_ok=True);os.chdir(a.out)
try:
 import numpy as np,warp as wp,yaml
 seed=json.loads((a.asset/'spec.json').read_text()).get('seed',0);random.seed(seed);np.random.seed(seed)
 from pygarment.meshgen.boxmeshgen import BoxMesh,Edge
 from pygarment.meshgen.sim_config import PathCofig,SimConfig
 from pygarment.meshgen.garment import Cloth
 Edge.name='pattern_edge'
 (a.out/'system.json').write_text(json.dumps({'bodies_default_path':str(source/'assets/bodies'),'body_samples_path':'','output':str(a.out)}))
 (a.out/'shirt_specification.json').write_bytes((a.asset/'pattern.json').read_bytes())
 paths=PathCofig(a.out,a.out,'shirt',body_name='mean_all',smpl_body=False)
 paths.g_specs.write_bytes(paths.in_g_spec.read_bytes())
 box=BoxMesh(paths.in_g_spec,res=json.loads((a.asset/'spec.json').read_text()).get('spacing_m',.025)*100);box.load();box.paths=paths
 paths.g_box_mesh.write_text('\n'.join('v '+' '.join(map(str,v)) for v in box.vertices)+'\n'+'\n'.join('f '+' '.join(str(i+1) for i in f) for f in box.faces)+'\n')
 box.save_segmentation();box.save_orig_lens();box.save_vertex_labels()
 cfg=yaml.safe_load((source/'assets/Sim_props/default_sim_props.yaml').read_text())['sim']['config'];cfg.update(resolution_scale=2.5,max_sim_steps=a.frames,max_sim_time=600,max_frame_time=None)
 config=SimConfig(cfg);wp.init();wp.set_device('cpu');t=time.monotonic();cloth=Cloth('shirt',config,paths)
 samples=[];last_clean=None;selected_frame=None
 for frame in range(a.frames):
  cloth.frame=frame;cloth.run_frame()
  if frame%50==0:
   count=int(cloth.count_self_intersections())
   if count==0:last_clean=cloth.current_verts.copy();selected_frame=frame
   r={'frame':frame,'seconds':time.monotonic()-t,'intersections':int(cloth.count_self_intersections())};samples.append(r);print(json.dumps(r),flush=True)
  if time.monotonic()-t>600:break
 final_count=int(cloth.count_self_intersections())
 failed_v=cloth.current_verts.copy()*.01;failed_v=failed_v[:,[0,2,1]];failed_v[:,1]*=-1;failed_v-=failed_v.mean(0)
 np.savez(a.out/'last_simulated_state.npz',positions=failed_v,faces=np.asarray(box.faces))
 if final_count==0:last_clean=cloth.current_verts.copy();selected_frame=frame
 if last_clean is None:raise ValueError('No self-intersection-free offline state found')
 cloth.save_frame();v=last_clean*.01;v=v[:,[0,2,1]];v[:,1]*=-1;v-=v.mean(0)
 np.savez(a.out/'prepared.npz',positions=v,faces=np.asarray(box.faces))
 (a.out/'result.json').write_text(json.dumps({'frames':frame+1,'wall_seconds':time.monotonic()-t,'self_intersections_upstream':0,'selected_frame':selected_frame,'last_simulated_frame_intersections':final_count,'export_selection':'latest sampled zero-intersection frame, independently audited after export','samples':samples,'warp_source':str(ROOT/'third_party/garment_warp'),'device':'cpu','method':'official Cloth.run_frame with body-part collision filters and original seam lengths'},indent=2))
except BaseException:
 (a.out/'failure.txt').write_text(traceback.format_exc());raise
