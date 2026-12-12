"""Record live renderer output, at simulation-time playback speed."""
import numpy as np

class Movie:
 def __init__(self,env,cameras,out,task):
  import imageio.v2 as imageio
  import carb
  from PIL import ImageFont
  self.env=env;self.cameras=cameras;self.out=out;self.task=task;self.frames=0
  self.font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',18)
  self.small=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',15)
  self.writer=imageio.get_writer(str(out/'force_test.mp4'),fps=25,codec='libx264',quality=8,macro_block_size=8,ffmpeg_params=['-pix_fmt','yuv420p'])
  settings=carb.settings.get_settings();settings.set('/rtx/rendermode','PathTracing');settings.set('/rtx/pathtracing/spp',8);settings.set('/rtx/pathtracing/totalSpp',64);settings.set('/rtx/pathtracing/maxBounces',6);settings.set('/rtx/pathtracing/optixDenoiser/enabled',True)
  for _ in range(20):env.sim.render()
 def capture(self,t,phase,details):
  from PIL import Image,ImageDraw
  # Multiple renders accumulate rays without advancing physics or changing poses.
  for _ in range(4):self.env.sim.render()
  images=[]
  for sensor in self.cameras:
   sensor.update(.04,force_recompute=True)
   images.append(Image.fromarray(sensor.data.output['rgb'][0,:,:,:3].cpu().numpy()))
  im=Image.new('RGB',(sum(x.width for x in images),images[0].height+80),(13,19,27));draw=ImageDraw.Draw(im)
  draw.text((14,5),f'{self.task} | D1 seed1001 | LIVE PHYSICS FORCE TEST | NOT ROBOT EXECUTION',font=self.font,fill='white')
  draw.text((14,29),f't = {t:05.2f} s | {phase} | playback 1x | full room / actual cables retained',font=self.small,fill=(184,212,231))
  x=0
  for k,pic in enumerate(images):
   im.paste(pic,(x,80));draw.text((x+14,53),details[k],font=self.small,fill=(245,210,130));x+=pic.width
  self.writer.append_data(np.asarray(im));self.frames+=1
  if self.frames in [1,125,250]:im.save(self.out/f'check_{self.frames:03d}.png')
 def close(self):self.writer.close()
