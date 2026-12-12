"""Install versioned Release resources with checksums; standard library only."""
from pathlib import Path
import argparse,hashlib,json,os,shutil,tarfile,time,urllib.request,urllib.parse

def digest(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(4*1024**2),b''):h.update(b)
 return h.hexdigest()

def safe(root,name):
 p=root/name
 if Path(name).is_absolute() or not p.resolve().is_relative_to(root.resolve()):raise ValueError('Unsafe resource path: '+name)
 return p

def download(url,dst,spec):
 if dst.exists() and dst.stat().st_size==spec['size'] and digest(dst)==spec['sha256']:return
 part=dst.with_suffix(dst.suffix+'.part')
 for attempt in range(3):
  try:
   offset=part.stat().st_size if part.exists() else 0
   if offset>=spec['size']:part.unlink();offset=0
   req=urllib.request.Request(url,headers={'Range':f'bytes={offset}-'} if offset else {})
   with urllib.request.urlopen(req,timeout=120) as response:
    resume=offset and getattr(response,'status',None)==206
    if resume and not response.headers.get('Content-Range','').startswith(f'bytes {offset}-'):raise ValueError('Invalid download range')
    with part.open('ab' if resume else 'wb') as out:shutil.copyfileobj(response,out,4*1024**2)
   if part.stat().st_size!=spec['size'] or digest(part)!=spec['sha256']:
    part.unlink();raise ValueError('Download checksum mismatch: '+dst.name)
   os.replace(part,dst);return
  except Exception:
   if attempt==2:raise
   time.sleep(attempt+1)

def install(root,manifest,groups,source=None,verify=False):
 root=Path(root).resolve();cache=root/'.resource-cache';cache.mkdir(parents=True,exist_ok=True)
 wanted={k:v for k,v in manifest['files'].items() if v['group']in groups}
 pending={}
 for name,spec in wanted.items():
  dst=safe(root,name)
  if dst.is_file() and dst.stat().st_size==spec['size'] and digest(dst)==spec['sha256']:continue
  pending[name]=spec
 if verify:
  if pending:raise RuntimeError(f'{len(pending)} resources missing or changed; rerun installer')
  print(f'Verified {len(wanted)} resources.');return
 packs=sorted({s['pack']for s in pending.values()})
 for pack in packs:
  ps=manifest['packs'][pack];archive=cache/pack
  base=source or manifest['base_url']
  if '://'not in base:base=Path(base).resolve().as_uri()+'/'
  print('Fetching',pack,flush=True);download(base.rstrip('/')+'/'+pack,archive,ps)
  targets={}
  for name,s in pending.items():
   if s['pack']==pack:targets.setdefault(s['sha256'],[]).append((name,s))
  found=set()
  with tarfile.open(archive,'r|gz')as tar:
   for member in tar:
    key=member.name.removeprefix('objects/')
    if member.name!='objects/'+key or key not in targets:continue
    if not member.isfile() or member.size!=targets[key][0][1]['size']:raise ValueError('Invalid resource entry')
    tmp=cache/(key+'.tmp');h=hashlib.sha256()
    with tar.extractfile(member)as inp,tmp.open('wb')as out:
     for block in iter(lambda:inp.read(4*1024**2),b''):h.update(block);out.write(block)
    if h.hexdigest()!=key:tmp.unlink();raise ValueError('Resource checksum mismatch')
    for name,s in targets[key]:
     dst=safe(root,name);dst.parent.mkdir(parents=True,exist_ok=True)
     # Separate copies preserve safe independent editing of each asset.
     stage=dst.with_name(dst.name+'.installing');shutil.copyfile(tmp,stage);stage.chmod(s['mode']);os.replace(stage,dst)
    tmp.unlink();found.add(key)
  if found!=set(targets):raise ValueError('Archive omits required resources')
 print(f'Resources ready: {len(wanted)} files. Download cache: {cache}',flush=True)

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--groups',nargs='+',choices=['benchmark','assets','robots'],default=None);p.add_argument('--source',help='Release URL or local folder for offline installation');p.add_argument('--verify',action='store_true');p.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[1]);a=p.parse_args()
 m=json.loads((a.root/'resources.json').read_text());install(a.root,m,a.groups or m.get('default_groups',['benchmark','assets']),a.source,a.verify)
if __name__=='__main__':main()
