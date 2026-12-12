import argparse,json,sys,os
from pathlib import Path
from .jobs import JobStore
from .store import ProjectStore
from .coordinator import Coordinator

def main():
    p=argparse.ArgumentParser(prog='autobench')
    p.add_argument('--workspace',default='workspace')
    sub=p.add_subparsers(dest='command',required=True)
    r=sub.add_parser('request');r.add_argument('project');r.add_argument('text');r.add_argument('--context',help='JSON file containing references/media and other request context')
    n=sub.add_parser('next');n.add_argument('--all',action='store_true')
    c=sub.add_parser('claim');c.add_argument('job_id');c.add_argument('--worker',default='current-codex-session');c.add_argument('--lease-seconds',type=int,default=900)
    s=sub.add_parser('submit');s.add_argument('job_id');s.add_argument('result_file');s.add_argument('--lease-token',required=True)
    a=sub.add_parser('resume');a.add_argument('job_id')
    a=sub.add_parser('show');a.add_argument('project');a.add_argument('--revision',type=int)
    a=sub.add_parser('compile');a.add_argument('project');a.add_argument('--revision',type=int);a.add_argument('--case-id');a.add_argument('--out',required=True)
    a=sub.add_parser('run');a.add_argument('request_file');a.add_argument('--out',required=True);a.add_argument('--paths',default='configs/local_paths.yaml');a.add_argument('--record-video',action='store_true');a.add_argument('--mode',choices=['reference','stopped_actions','pair'],default='reference')
    a=sub.add_parser('restore');a.add_argument('project');a.add_argument('revision',type=int)
    a=sub.add_parser('publish');a.add_argument('project');a.add_argument('--explicit',action='store_true');a.add_argument('--test-release',action='store_true')
    a=sub.add_parser('export');a.add_argument('release_id');a.add_argument('destination')
    a=sub.add_parser('api-run');a.add_argument('job_id');a.add_argument('--config',required=True);a.add_argument('--provider',required=True);a.add_argument('--live',action='store_true')
    a=sub.add_parser('budget-amend');a.add_argument('group');a.add_argument('kind');a.add_argument('limit',type=float);a.add_argument('--reason',required=True)
    a=sub.add_parser('override');a.add_argument('project');a.add_argument('source_id');a.add_argument('file')
    a=sub.add_parser('tools')
    a=sub.add_parser('eval-freeze');a.add_argument('input');a.add_argument('output')
    a=sub.add_parser('eval-summary');a.add_argument('plan');a.add_argument('records')
    a=sub.add_parser('native-soft',help='Native PhysX 107.3 surface/fluid diagnostics through RoboLab')
    a.add_argument('operation',choices=['build','probe','robot','check'])
    a.add_argument('--kind',choices=['surface','fluid'],default='surface')
    a.add_argument('--asset');a.add_argument('--spec');a.add_argument('--out',required=True)
    a.add_argument('--video',action='store_true');a.add_argument('--negative',action='store_true')
    a.add_argument('--isosurface',action='store_true')
    a.add_argument('--fold',action='store_true')
    a.add_argument('--tilt-fixture',action='store_true')
    a.add_argument('--float-probe',action='store_true')
    a.add_argument('--dry',action='store_true')
    a.add_argument('--studio',action='store_true')
    a.add_argument('--path-tracing',action='store_true')
    a.add_argument('--refinement',type=int,default=0)
    a.add_argument('--fabric-profile',choices=['cotton_jersey','cotton_woven','terry_towel','bedding_sheet'])
    a.add_argument('--dt',type=float,default=1/240)
    a.add_argument('--iterations',type=int)
    a.add_argument('--rest-offset',type=float)
    a.add_argument('--open-hand',action='store_true')
    a.add_argument('--grip-region',choices=['cuff','hem'],default='cuff')
    a.add_argument('--sleeve-fixture')
    a.add_argument('--receiver',choices=['tray','bowl','cylinder'])
    a.add_argument('--close-camera',action='store_true')
    a.add_argument('--slow-pour',action='store_true')
    a.add_argument('--motion')
    a.add_argument('--tint',nargs=3,type=float)
    a.add_argument('--steps',type=int,default=480)
    a.add_argument('--frames',type=int,default=180)
    a.add_argument('--appearance')
    a.add_argument('--support',choices=['box','cylinder'],default='box')
    a.add_argument('--bend',type=float)
    a.add_argument('--interaction',choices=['grasp_fold','sleeve','edge_pinch','garment_pinch','garment_play'],default='grasp_fold')
    args=p.parse_args();jobs=JobStore(args.workspace);store=ProjectStore(args.workspace)
    if args.command=='native-soft':
        import subprocess
        root=Path(__file__).resolve().parents[2] if (Path(__file__).resolve().parents[2]/"scripts").is_dir() else Path(__file__).resolve().parents[3]
        if args.operation=='build':
            cmd=[os.environ.get('HUMAFORGE_CLOTH_PYTHON',sys.executable),str(root/'scripts/native_soft_build.py'),'--out',args.out,'--kind',args.kind]
            if args.asset:cmd+=['--asset',str(Path(args.asset).resolve())]
            if args.spec:cmd+=['--spec',str(Path(args.spec).resolve())]
            if args.appearance:cmd+=['--appearance',str(Path(args.appearance).resolve())]
            cmd+=['--refinement',str(args.refinement)]
            if args.fabric_profile:cmd+=['--fabric-profile',args.fabric_profile]
            if args.tint is not None:cmd+=['--tint',*map(str,args.tint)]
        else:
            script={'probe':'native_soft_probe.py','robot':'native_soft_robot.py','check':'native_soft_runtime_check.py'}[args.operation]
            cmd=['bash',str(Path(os.environ.get('HUMAFORGE_ROBOLAB_ROOT',str(root/'third_party/robolab')))/'run.sh'),str(root/'scripts'/script),
                 '--kind',args.kind,'--out',str(Path(args.out).resolve())]
            if args.asset:cmd+=['--asset',str(Path(args.asset).resolve())]
            if args.video and args.operation=='probe':cmd+=['--video']
            if args.isosurface and args.operation in ('probe','robot','check'):cmd+=['--isosurface']
            if args.operation=='probe':
                cmd+=['--steps',str(args.steps)]
                cmd+=['--support',args.support]
                if args.appearance:cmd+=['--appearance',str(Path(args.appearance).resolve())]
                if args.bend is not None:cmd+=['--bend',str(args.bend)]
                cmd+=['--dt',str(args.dt)]
                if args.iterations:cmd+=['--iterations',str(args.iterations)]
                if args.rest_offset:cmd+=['--rest-offset',str(args.rest_offset)]
                for flag in ('fold','tilt_fixture','float_probe','dry','studio','path_tracing'):
                    if getattr(args,flag):cmd+=['--'+flag.replace('_','-')]
            if args.negative and args.operation=='robot':cmd+=['--negative']
            if args.operation=='robot':cmd+=['--mode',args.interaction,'--frames',str(args.frames),'--grip-region',args.grip_region]
            if args.operation=='robot' and args.open_hand:cmd+=['--open-hand']
            if args.operation=='robot' and args.sleeve_fixture:cmd+=['--sleeve-fixture',str(Path(args.sleeve_fixture).resolve())]
            if args.operation=='robot' and args.path_tracing:cmd+=['--path-tracing']
            if args.operation=='robot':
                if args.receiver:cmd+=['--receiver',args.receiver]
                if args.close_camera:cmd+=['--close-camera']
                if args.slow_pour:cmd+=['--slow-pour']
                if args.motion:cmd+=['--motion',str(Path(args.motion).resolve())]
            # The authoritative launcher waits and keeps the same lock until
            # exit. A preflight release/reacquire races other queued jobs.
            environment=dict(os.environ)
            environment.setdefault('ROBOLAB_SIMULATION_WAIT_SECONDS','600')
            return subprocess.run(cmd,check=True,env=environment)
        return subprocess.run(cmd,check=True)
    elif args.command=='request':
        import yaml
        paths=yaml.safe_load(Path('configs/local_paths.yaml').read_text()) if Path('configs/local_paths.yaml').exists() else None
        result=Coordinator(args.workspace,paths).request(args.project,args.text,json.loads(Path(args.context).read_text()) if args.context else None)
    elif args.command=='override':result=store.register_override(args.project,args.source_id,args.file)
    elif args.command=='tools':
        import yaml
        from .tools import default_registry
        result=default_registry(args.workspace,yaml.safe_load(Path('configs/local_paths.yaml').read_text())).contracts()
    elif args.command=='eval-freeze':
        from .evaluation import freeze_plan
        result=freeze_plan(args.output,**json.loads(Path(args.input).read_text()))
    elif args.command=='eval-summary':
        from .evaluation import summarize
        result=summarize(json.loads(Path(args.plan).read_text()),json.loads(Path(args.records).read_text()))
    elif args.command=='next':
        result=jobs.list(None if args.all else 'pending')
        if not args.all:
            with jobs.db() as db:current={r[0]:r[1] for r in db.execute('SELECT id,revision FROM projects')}
            result=[j for j in result if current.get(j['project_id'])==j['revision']]
    elif args.command=='claim':result=jobs.claim(args.job_id,args.worker,args.lease_seconds)
    elif args.command=='submit':result=jobs.submit(args.job_id,json.loads(Path(args.result_file).read_text()),args.lease_token)
    elif args.command=='resume':
        import yaml
        paths=yaml.safe_load(Path('configs/local_paths.yaml').read_text())
        result=Coordinator(args.workspace,paths).apply(args.job_id)
    elif args.command=='show':result=store.get(args.project,args.revision)
    elif args.command=='compile':
        from .compiler import compile_project
        result=compile_project(store,store.get(args.project,args.revision),Path(args.out),case_id=args.case_id)
    elif args.command=='run':
        import yaml
        from .runtime.receipts import execute_compiled
        request=json.loads(Path(args.request_file).read_text())
        if Path(request['budget_workspace']).resolve()!=store.root:raise ValueError('Run workspace must match the frozen budget workspace')
        modes=['reference','stopped_actions'] if args.mode=='pair' else [args.mode]
        request.update(episode_modes=modes,episodes=len(modes),record_video=args.record_video)
        request.pop('reserved_simulation_seconds',None)
        snapshot=store.get(request['project_id'],request['project_revision'])
        result=execute_compiled(request,Path(args.out),yaml.safe_load(Path(args.paths).read_text()),store=store,snapshot=snapshot)
    elif args.command=='restore':result=store.restore(args.project,args.revision)
    elif args.command=='publish':result=store.publish(args.project,explicit=args.explicit,test_release=args.test_release)
    elif args.command=='export':result=store.export(args.release_id,args.destination)
    elif args.command=='api-run':
        import yaml
        from .drivers.api import APIClient
        config=yaml.safe_load(Path(args.config).read_text())['providers'][args.provider]
        client=APIClient(config,budget_store=jobs);job=jobs.get(args.job_id)
        if not args.live:result={'live':False,'wire_request':client.build(job)}
        else:
            claim=jobs.claim(job['job_id'],'api:'+args.provider)
            if claim.get('state')=='completed':result=claim['result']
            else:
                result=client.call(job)
                jobs.submit(job['job_id'],result,claim['lease_token'])
    elif args.command=='budget-amend':
        jobs.amend_budget(args.group,args.kind,args.limit,args.reason);result={'group':args.group,'kind':args.kind,'limit':None,'ignored_legacy_limit':args.limit,'usage_preserved':True,'quota_policy':'metering_only'}
    print(json.dumps(result,ensure_ascii=False,indent=2))
if __name__=='__main__':main()
