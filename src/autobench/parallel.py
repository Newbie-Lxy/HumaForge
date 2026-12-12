"""Source ownership and short, merge-on-read publication transactions.

Resource jobs live in the existing JobStore database; assignments retain catalog IDs.
No lease expires merely because a heartbeat is old.
"""
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
import socket
import time
import uuid

from autobench.jobs import atomic_json

ROOT = Path(os.environ.get('AUTOBENCH_PROJECT_ROOT', str(Path(__file__).resolve().parents[2])))
BATCH = ROOT / 'workspace/humanoid_assets_20261020'
STATE = ROOT / 'workspace/asset_parallel_20261023'
GROUPS = {
    'W1': 'L01 L02 L05 K04 J04 J01 L06 L04 F14 F15 H04 I06 I09 I02 I07 I03 I05 I01'.split(),
    'W2': 'B04 B09 B02 B03 G01 G04 G03 G02 G05 G09 G10 F02 F05 F16 C09 H05 L07 L08 H08 F10 F11 F12 F13 C10 G06 G13 K08 K07'.split(),
    'W3': 'D04 A04 A05 I11 A07 A02 D02 D03 D07 D05 D08 D09 E09 H02 H01 H03 G07 G08 J03 J05 I08 I10 I12 K02 K03 K01 K05 K06'.split(),
}


@contextlib.contextmanager
def locked(path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a+') as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        yield


def identity(pid):
    try:
        p = Path('/proc') / str(pid)
        fields = (p / 'stat').read_text().rsplit(')', 1)[1].split()
        if fields[0] == 'Z':
            return None
        return dict(host=socket.gethostname(), boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                    pid=int(pid), start_ticks=fields[19], pgid=int(fields[2]))
    except FileNotFoundError:
        return None


def alive(owner):
    if not owner:
        return False
    if owner['host'] != socket.gethostname():
        return True  # Unknown remote status is occupied.
    try:
        return identity(owner['pid']) == owner
    except PermissionError:
        return True


def independent_sshd_session(pid, since_ticks):
    """Exclude only a stable SSH privilege-separation chain rooted before the job.

    Unknown ancestry, PID1 reparenting and ordinary same-user ancestors remain
    occupied. No environment contents or credentials are read here.
    """
    if since_ticks is None:
        return False
    def read(pid):
        p = Path('/proc') / str(pid)
        fields = (p / 'stat').read_text().rsplit(')', 1)[1].split()
        return (int(pid), int(fields[1]), int(fields[19]), p.stat().st_uid,
                (p / 'comm').read_text().strip())
    try:
        rows = [read(pid)]
        if rows[0][4] != 'sshd':
            return False
        for _ in range(16):
            parent = rows[-1][1]
            if parent <= 1:
                return False
            row = read(parent)
            if row[3] != 0 or row[4] != 'sshd' or row[2] > rows[-1][2]:
                return False
            rows.append(row)
            if row[2] < int(since_ticks):
                return all(read(r[0]) == r for r in rows)
        return False
    except (OSError, ValueError, IndexError):
        return False


def processes_with(tag, value, since_ticks=None):
    """Find surviving descendants even after reparenting / setsid. Same-user only."""
    needle = (tag + '=' + value).encode()
    result = []
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():
            continue
        try:
            if p.stat().st_uid != os.getuid():
                continue
            ident = identity(int(p.name))
            if not ident or (since_ticks is not None and int(ident['start_ticks']) < int(since_ticks)):
                continue
            if needle in (p / 'environ').read_bytes().split(b'\0'):
                if ident:
                    result.append(ident)
        except (FileNotFoundError, ProcessLookupError):
            pass
        except PermissionError:
            if independent_sshd_session(int(p.name), since_ticks):
                continue
            # Unknown / reparented / actual job ancestry remains occupied.
            result.append(dict(unknown_pid=int(p.name)))
    return result


def initialize():
    with locked(STATE / '.assignments.lock'):
        dest = STATE / 'assignments.json'
        if dest.exists():
            return json.loads(dest.read_text())
        snapshot = json.loads((BATCH / 'handoffs/unified_20261023/snapshot.json').read_text())
        sources = {r['source_id']: r for r in snapshot['source_records']}
        ids = sum(GROUPS.values(), [])
        assert len(ids) == len(set(ids)) == 74
        assert [len(v) for v in GROUPS.values()] == [18, 28, 28]
        records = {}
        for worker, group in GROUPS.items():
            for sid in group:
                r = sources[sid]
                records[sid] = dict(source_id=sid, worker=worker, asset_id=r['asset_id'],
                    case=str(BATCH / r['active_case']) if r['active_case'] else None,
                    run_directory=str(BATCH / r['run_directory']) if r['run_directory'] else None,
                    checkpoint=r['current_stage'], latest_snapshot_status=r['status'],
                    skipped_completed=r['formal_accepted'], status='completed' if r['formal_accepted'] else 'available',
                    revision=None, owner=None, claim_token=None, job_ids=[], progress_at=None)
        data = dict(schema_version=1, created_at=time.time(), groups=GROUPS, sources=records,
                    completed_skips=snapshot['completed_source_ids'],
                    excluded={s: sources[s] for s in ['E05', 'F04']},
                    model_preferences={'W1':'GPT6 Astra medium','W2':'Astra high','W3':'Astra high'})
        atomic_json(dest, data)
        return data


def claim(source, worker, pid, case=None, revision=None):
    with locked(STATE / '.assignments.lock'):
        path = STATE / 'assignments.json'
        data = json.loads(path.read_text()); item = data['sources'][source]
        if item['worker'] != worker:
            raise ValueError(f'{source} belongs to {item["worker"]}')
        # Recheck latest formal manifest, not just the initialization snapshot.
        manifest = BATCH / 'assets' / item['asset_id'] / 'manifest.json'
        if manifest.exists():
            m = json.loads(manifest.read_text())
            usd = m.get('files', m.get('asset_files', {})).get('usd')
            if m.get('validation_status') == 'accepted' and usd and (manifest.parent / usd).is_file():
                item.update(status='completed', skipped_completed=True)
                atomic_json(path, data)
                raise ValueError('Already formally completed; skipped')
        token = item.get('claim_token')
        if token and (alive(item['owner']) or processes_with('AUTOBENCH_CLAIM_TOKEN', token, (item.get('owner') or {}).get('start_ticks')) or active_jobs(source)):
            raise ValueError(f'{source} has a live or unreconciled owner/job: {item["owner"]}')
        owner = identity(pid)
        if not owner:
            raise ValueError('Owner PID must be alive; use the durable window/shell PID')
        item.setdefault('history', []).append({k:item.get(k) for k in ['owner','claim_token','status','checkpoint','progress_at']})
        item.update(owner=owner, claim_token=uuid.uuid4().hex, status='claimed', progress_at=time.time())
        if case is not None: item['case'] = str(Path(case).resolve())
        if revision is not None: item['revision'] = revision
        atomic_json(path, data)
        return item


def active_jobs(source):
    from autobench.resource_queue import store
    with store().db() as db:
        return [dict(r) for r in db.execute("SELECT id,state FROM resource_jobs WHERE source=? AND state IN ('queued','running')", (source,))]


def authorize(source, worker=None, token=None):
    if source not in sum(GROUPS.values(), []):
        return
    worker = worker or os.environ.get('AUTOBENCH_WORKER')
    token = token or os.environ.get('AUTOBENCH_CLAIM_TOKEN')
    item = json.loads((STATE / 'assignments.json').read_text())['sources'][source]
    if worker != item['worker'] or not token or token != item['claim_token'] or item['status'] != 'claimed':
        raise ValueError(f'{source}: atomic claim required; old production loop must hand off to {item["worker"]}')


def infer_source(values):
    import re
    text = ' '.join(map(str, values))
    found = set(re.findall(r'(?<![A-Za-z0-9])([A-L][0-9]{2})(?=[_ /.-]|$)', text))
    if len(found) == 1:
        return found.pop()
    return None


def progress(source, token, checkpoint=None, release=False):
    with locked(STATE / '.assignments.lock'):
        path = STATE / 'assignments.json'; data = json.loads(path.read_text()); item = data['sources'][source]
        if item['claim_token'] != token:
            raise ValueError('Claim token mismatch')
        tagged=processes_with('AUTOBENCH_CLAIM_TOKEN',token,(item.get('owner') or {}).get('start_ticks'))
        if release and (active_jobs(source) or tagged):
            # The caller may carry the token; exclude only its exact PID, never its children.
            others = [p for p in tagged if p.get('pid') not in (os.getpid(),(item.get('owner') or {}).get('pid'))]
            if active_jobs(source) or others:
                raise ValueError('Jobs/descendants still active; release refused')
        if checkpoint is not None: item['checkpoint'] = checkpoint
        item['progress_at'] = time.time()
        if release: item.update(status='available', owner=None, claim_token=None)
        atomic_json(path, data)
        return item


def merge_json(path, patch, lock_path=None):
    """Recursive field patch; callers supply only their own changed fields."""
    def merge(old, new):
        for k, v in new.items():
            if isinstance(v, dict) and isinstance(old.get(k), dict): merge(old[k], v)
            else: old[k] = v
    path = Path(path)
    with locked(lock_path or BATCH / '.report.lock'):
        data = json.loads(path.read_text()) if path.exists() else {}
        merge(data, patch); atomic_json(path, data)
    return data


def append_lesson(text, path=None):
    path = Path(path or ROOT / 'docs/asset_generation_lessons.md')
    marker = '<!-- parallel-lesson:' + hashlib.sha256(text.strip().encode()).hexdigest() + ' -->'
    with locked(BATCH / '.report.lock'):
        old = path.read_text() if path.exists() else ''
        if marker not in old:
            temp = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
            temp.write_text(old.rstrip() + '\n\n' + marker + '\n' + text.strip() + '\n')
            os.replace(temp, path)
    return marker
