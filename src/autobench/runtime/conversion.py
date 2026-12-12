"""Audited native Artisan URDF conversion, through the original Isaac launcher."""
from __future__ import annotations
import copy
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from autobench.jobs import JobStore,atomic_json,canonical


def _sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def inspect_conversion(asset:dict)->dict:
    """Expose the frozen native report without converting or running physics."""
    runtime=asset.get('runtime_asset') or {}
    if not runtime.get('usd_dir') or not runtime.get('conversion_sha256'):
        return {'status':'unavailable','reason':'No frozen conversion report identity'}
    path=Path(runtime['usd_dir'])/'conversion.json'
    try:
        raw=path.read_bytes()
        if hashlib.sha256(raw).hexdigest()!=runtime['conversion_sha256']:
            raise ValueError('Conversion report hash differs from selected asset')
        report=json.loads(raw)
        if report.get('source_hashes',{}).get('object.urdf')!=runtime.get('source_urdf_sha256'):
            raise ValueError('Conversion report source differs from selected asset')
        if _sha(Path(runtime['usd_dir'])/'object.usd')!=runtime.get('usd_sha256'):
            raise ValueError('Converted USD hash differs from selected asset')
        return {'status':'available','path':str(path),'sha256':runtime['conversion_sha256'],
                'report':report,'scope':'Frozen conversion evidence only; no new physics or robot acceptance.'}
    except (OSError,ValueError,TypeError) as exc:
        return {'status':'unavailable','reason':str(exc)}

def convert_asset(asset:dict,out:Path,*,robolab:Path,budget_workspace:Path,budget_group:str,timeout=600,motion='articulated',usd_python=None)->dict:
    """One bounded attempt. No retries, no API calls, no root-free manipulation claim.

    The original converter audits USD mechanics without sim.step; it occupies the
    Isaac resource lock and one simulation_runs reservation, zero physical seconds.
    The tool caller must preserve the old artifact's input refs when committing.
    """
    if type(timeout) not in (int,float) or not 0<timeout<=1200:raise ValueError('timeout must be finite 0..1200')
    if not budget_group:raise ValueError('Finite named budget group required')
    if motion not in ('articulated','free','fixed'):raise ValueError('Unknown asset motion mode')
    rigid=motion!='articulated'
    source=asset.get('source',{});prior=asset.get('runtime_asset',{})
    directory=asset.get('source_exports',prior.get('source_exports'))
    if not directory and source.get('path'):directory=str(Path(source['path']).parent)
    if not directory:raise ValueError('Missing accepted source export directory')
    directory=Path(directory).resolve();urdf=directory/'object.urdf'
    expected=source.get('sha256',prior.get('source_urdf_sha256'))
    if not expected or _sha(urdf)!=expected:raise ValueError('Source URDF hash mismatch')
    if not (directory/'manipulation.json').is_file():raise ValueError('Original converter requires Artisan manipulation.json')
    if rigid:
        contract=asset.get('validation_contract',{})
        if contract.get('version')!='static-rigid.v1' or not contract.get('path') or _sha(contract['path'])!=contract.get('sha256'):
            raise ValueError('Rigid mode requires the frozen accepted static-rigid.v1 contract')
        if not usd_python or not Path(usd_python).is_file():raise ValueError('Configure usd_python (or scenesmith_python) with usd-core and numpy for CPU rigid preparation')
    converter=Path(__file__).with_name('rigid_asset.py') if rigid else Path(robolab)/'integration/convert_asset.py'
    source_hashes={str(p.relative_to(directory)):_sha(p) for p in directory.rglob('*') if p.is_file()}
    for resource in asset.get('resources',[]):
        if not resource.get('sha256') or _sha(directory/resource['uri'])!=resource['sha256']:raise ValueError('Asset resource hash mismatch')
    out=Path(out).resolve()
    if out.exists():
        previous=json.loads((out/'conversion_manifest.json').read_text())
        if previous.get('status')!='completed' or previous.get('source_sha256')!=source_hashes or not previous.get('runtime_asset'):
            raise FileExistsError('Existing conversion cannot be reused: '+str(out))
        if previous.get('motion','articulated')!=motion:raise ValueError('Cached conversion has a different mounting mode')
        if previous['converter_sha256']!=_sha(converter):raise ValueError('Converter source changed since cached conversion')
        for relative,h in previous['output_sha256'].items():
            if _sha(out/relative)!=h:raise ValueError('Cached conversion dependency changed')
        previous['runtime_asset'].setdefault('usd_sha256',_sha(Path(previous['runtime_asset']['usd_dir'])/'object.usd'))
        bundle=copy.deepcopy(asset);bundle['runtime_asset']=previous['runtime_asset']
        return {'job_status':'completed','runtime_asset':previous['runtime_asset'],'asset_bundle':bundle,
            'manifest':previous,'evidence_path':str(out/'conversion_manifest.json'),'reused_verified_conversion':True}
    if not rigid:
        store=JobStore(budget_workspace)
        with store.db() as db:
            from autobench.jobs import budget_limits_for_group
            db.execute('INSERT OR IGNORE INTO budget_groups VALUES(?,?,?)',(budget_group,canonical(budget_limits_for_group(budget_group)),'{}'))
            store._charge(db,budget_group,'simulation_runs',1)
    out.mkdir(parents=True)
    robolab=Path(robolab).resolve();usd_dir=out/'converted'
    command=['bash',str(robolab/'run.sh'),'integration/convert_asset.py','--asset-dir',str(directory),'--out',str(usd_dir)]
    if rigid:command=[str(usd_python),str(converter),'--source',str(directory),'--motion',motion,'--out',str(usd_dir)]
    manifest={'kind':'native_rigid_cpu_preparation' if rigid else 'actual_native_conversion','motion':motion,'command':command,'cwd':str(robolab),'source_sha256':source_hashes,
        'converter_sha256':_sha(converter),'budget_group':budget_group,
        'reserved_simulation_runs':0 if rigid else 1,'reserved_simulation_seconds':0,'no_physics_steps':True,
        'robot_task_acceptance':False,'paid_api_calls':0,'timeout_s':timeout}
    atomic_json(out/'request.json',manifest)
    start=time.monotonic()
    with (out/'process.log').open('wb') as log:
        process=subprocess.Popen(command,cwd=robolab,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            code=process.wait(timeout=timeout);manifest.update(exit_code=code,status='completed' if code==0 else 'failed')
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGTERM)
            try:process.wait(timeout=10)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
            manifest.update(exit_code=process.returncode,status='timeout')
    manifest['elapsed_s']=time.monotonic()-start;runtime=None
    report_path=usd_dir/'conversion.json'
    if manifest['status']=='completed':
        try:
            report=json.loads(report_path.read_text())
            if report.get('pass') is not True:raise ValueError('Native conversion acceptance failed')
            for relative,expected_hash in source_hashes.items():
                if _sha(directory/relative)!=expected_hash:raise ValueError('Source mutated during conversion')
            for relative,expected_hash in report['source_hashes'].items():
                if _sha(directory/relative)!=expected_hash:raise ValueError('Converted source hash mismatch')
            if not (usd_dir/'object.usd').is_file():raise ValueError('Converted USD absent')
            runtime={'asset_id':asset.get('id',asset.get('asset_id',prior.get('asset_id'))),'candidate_id':asset.get('candidate_id',prior.get('candidate_id')),
                'source_exports':str(directory),'source_urdf_sha256':_sha(urdf),'usd_dir':str(usd_dir),
                'usd_sha256':_sha(usd_dir/'object.usd'),
                'conversion_sha256':_sha(report_path),'mechanics_scope':'Native fixed-root passive conversion; not a free rigid-object grasp acceptance'}
            if rigid:runtime.update(runtime_kind='usd_rigid',motion=motion,mass_kg=report['mass_kg'],
                mechanics_scope='Native single-rigid CPU mounting/inertia audit only; PhysX loading, contact and task acceptance not yet established')
            manifest['output_sha256']={str(p.relative_to(out)):_sha(p) for p in usd_dir.rglob('*') if p.is_file()}
        except Exception as exc:manifest.update(status='failed',diagnostic=str(exc))
    manifest['runtime_asset']=runtime
    atomic_json(out/'conversion_manifest.json',manifest)
    result={'job_status':manifest['status'],'runtime_asset':runtime,'manifest':manifest,'evidence_path':str(out/'conversion_manifest.json')}
    if runtime:
        result['asset_bundle']=copy.deepcopy(asset);result['asset_bundle']['runtime_asset']=runtime
    return result
