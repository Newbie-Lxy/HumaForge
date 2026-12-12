"""Standalone CPU contract inspection and physical-measurement replay."""
import argparse,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'evaluation'))
from cli import contract,replay
from rules import SPECS

def main():
 p=argparse.ArgumentParser()
 sub=p.add_subparsers(dest='command',required=True)
 sub.add_parser('list')
 c=sub.add_parser('contract');c.add_argument('task',choices=sorted(SPECS))
 c=sub.add_parser('replay');c.add_argument('task',choices=sorted(SPECS));c.add_argument('trace');c.add_argument('--out',required=True);c.add_argument('--max-gap',type=float,default=.025)
 a=p.parse_args()
 if a.command=='list':result=sorted(SPECS)
 elif a.command=='contract':result=contract(a.task)
 else:
  result=replay(a.trace,a.task,a.max_gap,'development')
  Path(a.out).write_text(json.dumps(result,indent=2,ensure_ascii=False))
 print(json.dumps(result,indent=2,ensure_ascii=False))
if __name__=='__main__':main()
