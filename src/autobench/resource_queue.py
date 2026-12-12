"""Persistent FIFO resource dispatch, extending the existing JobStore database.

The detached controller owns admission; detached runners own process lifetimes.
GPU file leases are inherited by the actual Isaac process. Recovery checks boot,
PID start time, surviving tagged descendants AND the kernel lease, never a TTL.
"""
import csv
import contextlib
import fcntl
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from autobench.jobs import JobStore, atomic_json, digest
from autobench.parallel import ROOT, STATE, GROUPS, locked, alive, identity, processes_with, authorize

TERMINAL = ('succeeded', 'failed', 'cancelled')
ENTRY = ROOT / 'scripts/asset_parallel.py'


def store():
    s = JobStore(ROOT / 'workspace')
    with s.read_db() as db:
        exists = db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='resource_jobs'").fetchone()
    if exists:
        return s
    with s.db() as db:
        db.execute('''CREATE TABLE IF NOT EXISTS resource_jobs (
            seq INTEGER PRIMARY KEY AUTOINCREMENT, id TEXT UNIQUE, request_key TEXT UNIQUE,
            source TEXT, worker TEXT, resource TEXT, state TEXT, created REAL, body TEXT)''')
    return s


def get(job_id):
    with store().read_db() as db:
        row = db.execute('SELECT body FROM resource_jobs WHERE id=?', (job_id,)).fetchone()
    if not row: raise ValueError('Unknown job ' + job_id)
    return json.loads(row[0])


def save(db, job):
    db.execute('UPDATE resource_jobs SET state=?,body=? WHERE id=?',
               (job['state'], json.dumps(job), job['id']))


def update(job_id, **values):
    with store().db() as db:
        job = json.loads(db.execute('SELECT body FROM resource_jobs WHERE id=?',(job_id,)).fetchone()[0])
        job.update(values); save(db, job)
    return job


def jobs():
    with store().read_db() as db:
        rows = db.execute('SELECT body FROM resource_jobs ORDER BY seq').fetchall()
    return [json.loads(r[0]) for r in rows]


def submit(command, worker, source, resource='gpu', required_mib=9000, result=None,
           cwd=None, env=None, request_key=None, timeout=None):
    if resource not in ('gpu', 'native_cpu', 'cpu'):
        raise ValueError('Unknown resource')
    if os.environ.get('AUTOBENCH_RESOURCE_JOB'):
        parent = get(os.environ['AUTOBENCH_RESOURCE_JOB'])
        if parent['resource'] == resource:
            raise ValueError('Nested same-resource submission would deadlock; reuse the current lease or end this stage')
    env = dict(env or {})
    authorize(source, worker, env.get('AUTOBENCH_CLAIM_TOKEN'))
    cwd = str(Path(cwd or os.getcwd()).resolve())
    key = request_key or digest(dict(command=command, cwd=cwd, source=source, worker=worker))
    release_path=STATE/'current_version.json'
    release=json.loads(release_path.read_text()) if release_path.exists() else None
    if release:
        code=Path(release['path'])
        pinned=[]
        for arg in command:
            path=Path(arg)
            if str(path).startswith(str(ROOT/'scripts')+'/') and (code/'scripts'/path.name).is_file():
                arg=str(code/'scripts'/path.name)
            elif path==ROOT.parent/'robolab_repro/integration/launch.py':
                arg=str(code/'robolab/integration/launch.py')
            pinned.append(arg)
        command=pinned
        env.update(AUTOBENCH_CODE_ROOT=str(code),AUTOBENCH_FROZEN_LAUNCHER=str(code/'robolab/integration/launch.py'))
        env['PYTHONPATH']=str(code/'src')+os.pathsep+env.get('PYTHONPATH','')
    s = store()
    assigned=source in sum(GROUPS.values(),[])
    # Serialize queue submissions. The worker processes can still run in
    # parallel, but SQLite admission and commit must not race across dozens
    # of launcher processes.
    with locked(STATE/'.resource_submit.lock'):
      with locked(STATE/'.assignments.lock') if assigned else contextlib.nullcontext():
        with s.db() as db:
            authorize(source, worker, env.get('AUTOBENCH_CLAIM_TOKEN'))
            old = db.execute('SELECT body FROM resource_jobs WHERE request_key=?',(key,)).fetchone()
            if old: return json.loads(old[0])
            old = db.execute("SELECT id FROM resource_jobs WHERE worker=? AND resource=? AND state IN ('queued','running')",(worker,resource)).fetchone()
            if old: raise ValueError(f'{worker} already has an outstanding {resource} job: {old[0]}')
            jid = uuid.uuid4().hex
            directory = STATE / 'jobs' / jid; directory.mkdir(parents=True)
            for name in ('tmp','config','data','logs'): (directory / name).mkdir()
            job = dict(id=jid, request_key=key, source=source, worker=worker, resource=resource,
                state='queued', created=time.time(), command=command, cwd=cwd, env=env,
                required_mib=required_mib, result=str(Path(result).resolve()) if result else None,
                timeout=timeout, directory=str(directory), log=str(directory/'process.log'),
                runner=None, child=None, gpu=None, exit_code=None,code_version=release)
            db.execute('INSERT INTO resource_jobs(id,request_key,source,worker,resource,state,created,body) VALUES(?,?,?,?,?,?,?,?)',
                (jid,key,source,worker,resource,'queued',job['created'],json.dumps(job)))
        if assigned:
            assignments=STATE/'assignments.json';data=json.loads(assignments.read_text());item=data['sources'][source]
            item['job_ids'].append(jid);item.update(last_job_id=jid,progress_at=time.time())
            atomic_json(assignments,data)
    ensure_controller()
    return job


def ensure_controller():
    STATE.mkdir(parents=True, exist_ok=True)
    env={k:v for k,v in os.environ.items() if not k.startswith('AUTOBENCH_') and k!='CUDA_VISIBLE_DEVICES'}
    env['AUTOBENCH_PROJECT_ROOT']=str(ROOT)
    env['AUTOBENCH_CODE_ROOT']=str(ROOT)
    env['AUTOBENCH_FROZEN_LAUNCHER']=os.environ.get('AUTOBENCH_FROZEN_LAUNCHER', str(ROOT/'workspace/maintenance_recovery_20261030/code/robolab_repro/integration/launch.py'))
    with (STATE/'controller.log').open('a') as log:
        subprocess.Popen([sys.executable, str(ENTRY), '_controller'], stdout=log, stderr=log,
                         stdin=subprocess.DEVNULL, start_new_session=True, close_fds=True,env=env)


def query_gpu():
    from autobench.gpu_inventory import query
    return query()


def try_lock(path, mode=fcntl.LOCK_EX):
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
    stream = path.open('a+')
    try: fcntl.flock(stream, mode | fcntl.LOCK_NB)
    except BlockingIOError: stream.close(); return None
    return stream


def gpu_lock(gpu, worker=None):
    # A window keeps its resource range; separate windows may share a GPU when
    # configured and when their combined peak reservations fit. No global slot.
    suffix='.'+digest(worker)[:12] if worker else ''
    return STATE / 'locks' / (gpu['uuid']+suffix+'.lock')


def finish(job, exit_code, reason=None):
    valid = exit_code == 0 and reason is None
    result_value = None
    if job['result']:
        try:
            result_value = json.loads(Path(job['result']).read_text())
            valid = valid and (result_value.get('pass') is True or result_value.get('status') == 'accepted_asset')
        except (OSError, ValueError): valid = False
    return update(job['id'], state='succeeded' if valid else 'failed', exit_code=exit_code,
                  finished=time.time(), reason=reason, result_verified=valid, result_record=result_value)


def reconcile(job):
    if alive(job.get('runner')):
        return
    descendants = processes_with('AUTOBENCH_RESOURCE_JOB', job['id'],(job.get('runner') or {}).get('start_ticks',job.get('admission_ticks')))
    if descendants:
        update(job['id'], recovery='runner lost; retaining reservation for descendants', survivors=descendants)
        return
    lease = try_lock(Path(job['lease_path'])) if job.get('lease_path') else (try_lock(gpu_lock(job['gpu'])) if job.get('gpu') else None)
    if job.get('gpu') and lease is None:
        return
    if lease: lease.close()
    receipt = Path(job['directory'])/'exit.json'
    if receipt.exists():
        r = json.loads(receipt.read_text()); finish(job,r['exit_code'],r.get('reason'))
    else:
        finish(job, -255, 'controller/runner lost; all actual processes and kernel lease confirmed gone; exit code unavailable')


def gpu_growth_margin_mib(gpu, worker, config):
    """Optional worker-specific headroom; all existing workers keep defaults.

    This is additional to the job's peak reservation and other jobs' unused
    reservations. An explicit small-render worker may reserve less growth
    space without changing ownership checks or another worker's admission.
    Invalid overrides fail closed to the existing 8 GiB margin.
    """
    if not gpu['processes']:
        return 3072
    worker_config = config.get('workers', {}).get(worker, {})
    margin = worker_config.get('external_process_growth_margin_mib', 8192)
    if type(margin) is not int or margin < 1024:
        return 8192
    return margin


def controller():
    lock = try_lock(STATE/'.controller.lock')
    if lock is None: return
    atomic_json(STATE/'controller.json', identity(os.getpid()))
    while True:
        try:
            for job in jobs():
                if job['state'] == 'running': reconcile(job)
            current = jobs(); running = [j for j in current if j['state'] == 'running']
            available = None
            # Windows have independent resource ranges. One temporarily full
            # range never blocks another window. FIFO is only a fallback inside
            # a shared range, not a mandatory turn-taking policy.
            blocked = set()
            for job in sorted(current,key=lambda j:j['resource']=='gpu'):
                resource = job['resource']
                if job['state'] != 'queued': continue
                gate = slot = None; selected = None
                if resource == 'gpu':
                    gate = try_lock(ROOT.parent/'robolab_repro/.simulation.lock', fcntl.LOCK_SH)
                    if gate is None: blocked.add(resource); continue
                    if available is None: available = query_gpu()
                    config_path = STATE/'config.json'
                    config = json.loads(config_path.read_text()) if config_path.exists() else {}
                    allowed = config.get('gpu_uuids')
                    requested = job['env'].get('CUDA_VISIBLE_DEVICES','').split(',')
                    window_gpu=config.get('workers',{}).get(job['worker'],{}).get('gpu_uuid')
                    for gpu in sorted(available,key=lambda g:(bool(g['processes']),-int(g['memory.free']))):
                        if window_gpu and gpu['uuid']!=window_gpu: continue
                        if allowed and gpu['uuid'] not in allowed: continue
                        if requested != [''] and gpu['uuid'] not in requested and gpu['index'] not in requested: continue
                        residents=[j for j in running if j.get('gpu') and j['gpu']['uuid']==gpu['uuid']]
                        unconsumed=0
                        for resident in residents:
                            pid=str((resident.get('child') or {}).get('pid',''))
                            usage=max([int(p['memory'].split()[0]) for p in gpu['processes'] if p['pid']==pid] or [0])
                            unconsumed+=max(0,resident['required_mib']-usage)
                        # Existing external processes are left alone. Their used
                        # memory plus an additional growth margin is reserved.
                        margin=gpu_growth_margin_mib(gpu,job['worker'],config)
                        if int(gpu['memory.free']) < job['required_mib'] + margin + unconsumed: continue
                        slot = try_lock(gpu_lock(gpu,job['worker']))
                        if slot: selected = gpu; break
                    if selected is None:
                        update(job['id'],queue_reason='Assigned GPU range currently lacks peak memory plus safety margin; other windows continue',last_resource_check=time.time())
                        gate.close(); blocked.add(resource); continue
                else:
                    limit = 4
                    if sum(j['resource']==resource for j in running) >= limit:
                        blocked.add(resource); continue
                try:
                    # Commit reservation before spawn; child waits until its identity is recorded.
                    job = update(job['id'], state='running', gpu=selected, admitted=time.time(),
                        admission_ticks=identity(os.getpid())['start_ticks'],
                        lease_path=str(gpu_lock(selected,job['worker'])) if selected else None)
                    fds = [f.fileno() for f in (gate,slot) if f]
                    runner_env = dict(os.environ, AUTOBENCH_RESOURCE_JOB=job['id'])
                    with (Path(job['directory'])/'runner.log').open('a') as log:
                        proc = subprocess.Popen([sys.executable,str(ENTRY),'_run',job['id']],
                            env=runner_env, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                            start_new_session=True, pass_fds=tuple(fds))
                    update(job['id'],runner=identity(proc.pid), lease_fds=fds)
                    running.append(job)
                finally:
                    if gate: gate.close()
                    if slot: slot.close()
        except Exception as exc:
            print(time.time(), type(exc).__name__, str(exc), flush=True)
        # Reap controller's finished runners (no busy polling / zombie accumulation).
        try:
            while os.waitpid(-1,os.WNOHANG)[0]: pass
        except ChildProcessError: pass
        time.sleep(1)


def run(job_id):
    job = get(job_id)
    while not job.get('runner'):
        time.sleep(.05); job = get(job_id)
    if job['runner'] != identity(os.getpid()):
        raise RuntimeError('Runner identity mismatch')
    directory = Path(job['directory'])
    env = dict(os.environ); env.update(job['env'])
    env.update(AUTOBENCH_RESOURCE_JOB=job_id, AUTOBENCH_WORKER=job['worker'], AUTOBENCH_SOURCE=job['source'],
               TMPDIR=str(directory/'tmp'), XDG_CONFIG_HOME=str(directory/'config'),
               AUTOBENCH_JOB_DIR=str(directory), PYTHONUNBUFFERED='1')
    if job['gpu']:
        env.update(CUDA_DEVICE_ORDER='PCI_BUS_ID', CUDA_VISIBLE_DEVICES=job['gpu']['uuid'],
            AUTOBENCH_GPU_UUID=job['gpu']['uuid'], AUTOBENCH_GPU_INDEX=job['gpu']['index'],
            AUTOBENCH_GPU_LEASE='1')
    env.setdefault('PYTHONPATH', str(ROOT/'src'))
    cores=sorted(os.sched_getaffinity(0))
    order=['W1','W2','W3','SCENE']
    index=order.index(job['worker']) if job['worker'] in order else int(digest(job['worker'])[:4],16)%max(1,len(cores)//4)
    selected_cores=cores[(index*4)%len(cores):((index*4)%len(cores))+4]
    os.sched_setaffinity(0,selected_cores)
    update(job_id,cpu_affinity=selected_cores)
    command = job['command']
    # The actual child inherits kernel leases. A dead runner cannot release its GPU early.
    fds = tuple(job.get('lease_fds', []))
    with Path(job['log']).open('a') as log:
        proc = subprocess.Popen(command,cwd=job['cwd'],env=env,stdout=log,stderr=log,
            stdin=subprocess.DEVNULL,start_new_session=True,pass_fds=fds)
        job = update(job_id, child=identity(proc.pid), started=time.time())
        deadline = time.monotonic()+job['timeout'] if job['timeout'] else None
        reason = None
        next_sample = 0
        while proc.poll() is None:
            if job['gpu'] and time.monotonic() >= next_sample:
                try:
                    gpus=query_gpu()
                    with (directory/'gpu_usage.jsonl').open('a') as sample:
                        sample.write(json.dumps(dict(time=time.time(),gpus=gpus))+'\n')
                except Exception as exc:
                    with (directory/'gpu_monitor_errors.log').open('a') as errors: errors.write(str(exc)+'\n')
                next_sample=time.monotonic()+2
            if deadline and time.monotonic() >= deadline:
                reason='execution_timeout (queue wait excluded)'
                if alive(job['child']): os.killpg(proc.pid, signal.SIGTERM)
                try: proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    if alive(job['child']): os.killpg(proc.pid, signal.SIGKILL)
                break
            time.sleep(.5)
        actual_code = proc.wait()
        code = 124 if reason else actual_code
        update(job_id,process_exit_code=actual_code)
    # Descendants which changed process group still retain the job tag.
    while True:
        survivors = [p for p in processes_with('AUTOBENCH_RESOURCE_JOB',job_id,job['runner']['start_ticks']) if p.get('pid') != os.getpid()]
        if not survivors: break
        update(job_id, survivors=survivors, recovery='waiting for actual descendants to exit')
        time.sleep(1)
    atomic_json(directory/'exit.json',dict(exit_code=code,reason=reason,time=time.time()))
    finish(job,code,reason)


def wait(job_id, seconds=None, stream=False):
    ensure_controller()
    start=time.monotonic(); offset=0
    while True:
        job=get(job_id)
        if stream and Path(job['log']).exists():
            with Path(job['log']).open(errors='replace') as f:
                f.seek(offset); chunk=f.read(); offset=f.tell()
            if chunk: print(chunk,end='',flush=True)
        if job['state'] in TERMINAL: return job
        if seconds is not None and time.monotonic()-start >= seconds: return job
        time.sleep(1)


def cancel(job_id):
    with store().db() as db:
        job=json.loads(db.execute('SELECT body FROM resource_jobs WHERE id=?',(job_id,)).fetchone()[0])
        if job['state']!='queued': raise ValueError('Only queued jobs can be cancelled; running jobs retain ownership until exit')
        job.update(state='cancelled',finished=time.time()); save(db,job)
    return job
