import multiprocessing
def main():
    import argparse,json,time
    from pathlib import Path
    p=argparse.ArgumentParser();p.add_argument('--scene',required=True);p.add_argument('--out',required=True);p.add_argument('--width',type=int,default=3200);p.add_argument('--height',type=int,default=1800);p.add_argument('--samples',type=int,default=128)
    from isaaclab.app import AppLauncher
    AppLauncher.add_app_launcher_args(p);a,_=p.parse_known_args();cfg=vars(a).copy();cfg.update(width=1280,height=720,enable_cameras=True,renderer='PathTracing');app=AppLauncher(cfg).app
    import omni.usd,omni.replicator.core as rep,carb,numpy as np
    from PIL import Image
    out=Path(a.out);out.mkdir(parents=True,exist_ok=True)
    try:
     settings=carb.settings.get_settings();settings.set_bool('/app/player/playSimulations',False);settings.set_bool('/omni/replicator/captureOnPlay',False);settings.set('/rtx/rendermode','PathTracing');settings.set('/rtx/pathtracing/spp',8);settings.set('/rtx/pathtracing/totalSpp',a.samples);settings.set('/rtx/pathtracing/maxBounces',8);settings.set('/rtx/pathtracing/optixDenoiser/enabled',True);settings.set('/rtx/post/tonemap/op',6);settings.set('/rtx/post/histogram/enabled',False);settings.set_float('/rtx/post/tonemap/filmIso',145.)
     omni.usd.get_context().open_stage(a.scene)
     for _ in range(50):app.update()
     product=rep.create.render_product('/World/Camera',(a.width,a.height));ann=rep.AnnotatorRegistry.get_annotator('rgb');ann.attach(product)
     for i in range(160):
      app.update()
      if i%40==0:print('RENDER',i,flush=True)
     rgb=np.array(ann.get_data());assert rgb.ndim==3 and rgb.std()>2
     Image.fromarray(rgb[...,:3]).save(out/'robots_24.png')
     (out/'render_status.json').write_text(json.dumps({'robots':24,'resolution':[a.width,a.height],'samples':a.samples,'simulation_steps':0,'source':a.scene,'render':'Isaac native USD path tracing'},indent=2));print('SAVED',out/'robots_24.png',flush=True)
    finally:app.close()

if __name__ == '__main__' and multiprocessing.current_process().name == 'MainProcess':
    main()
