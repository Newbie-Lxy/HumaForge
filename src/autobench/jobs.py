"""Durable, transactional model jobs. No model or network is invoked here."""
from __future__ import annotations
import hashlib, json, sqlite3, time, uuid, math
from pathlib import Path
from contextlib import contextmanager,closing


def canonical(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(',', ':'), allow_nan=False)


def digest(value):
    return hashlib.sha256(canonical(value).encode()).hexdigest()


def atomic_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
    temp.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False))
    temp.replace(path)


class Conflict(ValueError): pass
class BudgetExceeded(RuntimeError): pass


class SchemaReadLockTimeout(TimeoutError):
    """Infrastructure contention before store initialization, safe to retry later."""
    def __init__(self, path, attempts, elapsed, timeout):
        self.path = str(path)
        self.boundary = 'schema_read'
        self.attempts = attempts
        self.elapsed = elapsed
        self.timeout = timeout
        super().__init__(f'JobStore infrastructure schema read lock timeout: '
                         f'path={self.path}, attempts={attempts}, elapsed={elapsed:.6f}s, '
                         f'timeout={timeout:.6f}s; no initialization write was attempted')

# User instruction 2026-10-21: local quotas are removed project-wide.
# The legacy API/table names remain compatible, but all six counters only meter.
BUDGET_COUNTERS = frozenset(('asset_candidates', 'simulation_runs',
    'model_decisions', 'asset_repairs', 'simulation_seconds', 'paid_api_usd'))
USAGE_ONLY_COUNTERS = OPTIONAL_TOTAL_COUNTERS = BUDGET_COUNTERS


def budget_config_for_group(group):
    import yaml
    path = Path(__file__).resolve().parents[2] / 'configs/budgets.yaml'
    config = yaml.safe_load(path.read_text())
    config.pop('group_overrides', None)
    for key in BUDGET_COUNTERS:
        config.pop(key, None)
    config['quota_policy'] = 'metering_only'
    return config


def budget_limits_for_group(group, defaults=None):
    """Legacy launch defaults cannot reinstate removed local quotas."""
    return {}


def valid_budget_limit(kind, value):
    return ((value is None and kind in OPTIONAL_TOTAL_COUNTERS)
            or (isinstance(value, (int, float)) and math.isfinite(value) and value >= 0))


class JobStore:
    def __init__(self, workspace, *, schema_read_timeout=90.):
        self.root = Path(workspace).resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.db_path = self.root / 'jobs.sqlite3'
        # Opening an existing store for status queries must not take a writer
        # reservation. Keep initialization idempotent for simultaneous first use.
        tables = self._read_schema_tables(schema_read_timeout)
        if {'jobs', 'projects', 'budget_groups', 'failures', 'audit'} <= tables:
            return
        with self.db() as db:
            db.executescript('''
            CREATE TABLE IF NOT EXISTS jobs(id TEXT PRIMARY KEY, project TEXT, revision INTEGER,
              key TEXT UNIQUE, body TEXT, state TEXT, owner TEXT, lease TEXT, expires REAL,
              result TEXT, created REAL);
            CREATE TABLE IF NOT EXISTS projects(id TEXT PRIMARY KEY, revision INTEGER);
            CREATE TABLE IF NOT EXISTS budget_groups(id TEXT PRIMARY KEY, limits TEXT, usage TEXT);
            CREATE TABLE IF NOT EXISTS failures(key TEXT PRIMARY KEY, count INTEGER, evidence TEXT, paused INTEGER);
            CREATE TABLE IF NOT EXISTS audit(seq INTEGER PRIMARY KEY AUTOINCREMENT, time REAL, kind TEXT, body TEXT);
            ''')

    def _read_schema_tables(self, timeout):
        # Retry only this fixed read. Never replay schema creation, a yielded
        # transaction, commit, resource launch, or any caller-supplied operation.
        if isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or not math.isfinite(timeout) or timeout < 0:
            raise ValueError('Finite nonnegative schema read timeout required')
        started = time.monotonic()
        deadline = started + timeout
        attempts = 0
        last_busy = None
        while True:
            remaining = max(0., deadline-time.monotonic())
            if attempts and remaining <= 0.:
                raise SchemaReadLockTimeout(self.db_path, attempts,
                    time.monotonic()-started, timeout) from last_busy
            attempts += 1
            try:
                with closing(sqlite3.connect(self.db_path, timeout=min(.25, remaining), isolation_level=None)) as db:
                    with closing(db.execute('PRAGMA query_only=ON')):
                        pass
                    with closing(db.execute("SELECT name FROM sqlite_master WHERE type='table'")) as cursor:
                        return {row[0] for row in cursor.fetchall()}
            except sqlite3.OperationalError as exc:
                code = getattr(exc, 'sqlite_errorcode', None)
                if not isinstance(code, int) or code & 0xff not in (sqlite3.SQLITE_BUSY, sqlite3.SQLITE_LOCKED):
                    raise
                last_busy = exc
            remaining = deadline-time.monotonic()
            if remaining <= 0.:
                raise SchemaReadLockTimeout(self.db_path, attempts,
                    time.monotonic()-started, timeout) from last_busy
            time.sleep(min(.01 * 2**min(attempts-1, 7), 1., remaining))

    @contextmanager
    def db(self, *, busy_timeout=30, begin_attempts=3):
        if busy_timeout < 0 or not isinstance(begin_attempts, int) or begin_attempts < 1:
            raise ValueError('Nonnegative busy timeout and positive begin attempts required')
        db = sqlite3.connect(self.db_path, timeout=busy_timeout)
        db.row_factory = sqlite3.Row
        try:
            # Retry only acquisition, before caller code can mutate anything.
            # Never replay a yielded transaction or an uncertain commit.
            for attempt in range(begin_attempts):
                try:
                    db.execute('BEGIN IMMEDIATE')
                    break
                except sqlite3.OperationalError as exc:
                    code = getattr(exc, 'sqlite_errorcode', 0) & 0xff
                    if code not in (sqlite3.SQLITE_BUSY, sqlite3.SQLITE_LOCKED) or attempt + 1 == begin_attempts:
                        raise
                    time.sleep(.05 * (attempt + 1))
            yield db
            db.commit()
        except BaseException:
            db.rollback()
            raise
        finally: db.close()

    @contextmanager
    def read_db(self):
        with closing(sqlite3.connect(self.db_path, timeout=30, isolation_level=None)) as db:
            db.row_factory = sqlite3.Row
            db.execute('PRAGMA query_only=ON')
            yield db

    def _audit(self, db, kind, body):
        db.execute('INSERT INTO audit(time,kind,body) VALUES(?,?,?)', (time.time(), kind, canonical(body)))

    def set_revision(self, project_id, revision):
        with self.db() as db:
            old = db.execute('SELECT revision FROM projects WHERE id=?', (project_id,)).fetchone()
            if old and revision < old[0]: raise Conflict('Revision cannot move backwards; restore as a new revision')
            db.execute('INSERT INTO projects VALUES(?,?) ON CONFLICT(id) DO UPDATE SET revision=excluded.revision', (project_id, revision))

    def configure_budget(self, group, limits):
        if not all(valid_budget_limit(k, v) for k, v in limits.items()):
            raise ValueError('Legacy counter declarations must be finite nonnegative numbers or null')
        with self.db() as db:
            db.execute('INSERT OR IGNORE INTO budget_groups VALUES(?,?,?)', (group, '{}', '{}'))
            db.execute('UPDATE budget_groups SET limits=? WHERE id=?', ('{}', group))
            self._audit(db, 'metering_group_configured', {'group': group,
                'ignored_legacy_limits': limits, 'quota_policy': 'metering_only'})

    def _charge(self, db, group, kind, amount):
        if not isinstance(amount,(int,float)) or not math.isfinite(amount) or amount < 0: raise ValueError('Finite nonnegative reservation required')
        if kind not in BUDGET_COUNTERS: raise ValueError('Unknown usage counter: ' + kind)
        from .recovery_budget import routed
        if kind in ('model_decisions','simulation_runs','simulation_seconds') and routed(db, group):
            self._audit(db, 'legacy_charge_routed_to_recovery_execution', {'group':group,'kind':kind,'amount':amount})
            return
        db.execute('INSERT OR IGNORE INTO budget_groups VALUES(?,?,?)', (group, '{}', '{}'))
        row = db.execute('SELECT usage FROM budget_groups WHERE id=?', (group,)).fetchone()
        usage = json.loads(row['usage'])
        usage[kind] = usage.get(kind, 0) + amount
        db.execute('UPDATE budget_groups SET usage=? WHERE id=?', (canonical(usage), group))
        self._audit(db, 'budget_charge', {'group':group,'kind':kind,'amount':amount})

    def charge(self, group, kind, amount=1):
        with self.db() as db: self._charge(db, group, kind, amount)

    def amend_budget(self, group, kind, limit, reason):
        if not reason or kind not in BUDGET_COUNTERS or not valid_budget_limit(kind, limit):
            raise ValueError('Explicit reason and valid usage counter required')
        with self.db() as db:
            row=db.execute('SELECT limits,usage FROM budget_groups WHERE id=?',(group,)).fetchone()
            if not row:raise KeyError(group)
            limits,usage=json.loads(row[0]),json.loads(row[1])
            previous=limits.get(kind)
            limits.pop(kind, None)
            db.execute('UPDATE budget_groups SET limits=? WHERE id=?',(canonical(limits),group))
            self._audit(db,'explicit_budget_amendment',{'group':group,'kind':kind,'old_limit':previous,'new_limit':None,
                'ignored_requested_limit':limit,'reason':reason,'quota_policy':'metering_only'})

    def create(self, project_id, revision, role, objective, context=None, output_schema=None,
               budget_group=None, idempotency_key=None, **kwargs):
        context = context or {}
        group = budget_group or project_id
        budget_config=budget_config_for_group(group)
        numeric_limits={k:v for k,v in budget_config.items() if k in BUDGET_COUNTERS}
        # Freeze per-stage model selection into the input identity, including
        # native provider jobs. Changing settings never rewrites an in-flight job.
        from .model_settings import ModelSettings
        explicit_selection='model_settings' in kwargs
        selection=kwargs.pop('model_settings',None)
        if selection is None:
            selection=ModelSettings(self.root).resolve('research_chat' if kwargs.get('surface')=='research_chat' else role)
        body = dict(project_id=project_id, revision=revision, role=role, objective=objective,
                    context=context, output_schema=output_schema or {}, budget_group=group,
                    schema_version='1', budget_config=budget_config, model_settings=selection, driver=kwargs.pop('driver',{'kind':'codex','paid_api_enabled':False}), **kwargs)
        input_digest = digest(body)
        key = project_id + ':' + (idempotency_key or uuid.uuid4().hex)
        with self.db() as db:
            row = db.execute('SELECT body FROM jobs WHERE key=?', (key,)).fetchone()
            if row:
                previous = json.loads(row[0])
                comparison=dict(body)
                if not explicit_selection and 'model_settings' in previous:
                    comparison['model_settings']=previous['model_settings']
                # Existing request identity includes its original policy, just
                # as it includes its original implicit model selection. A
                # runtime timeout amendment must not rewrite a checkpoint.
                if 'budget_config' in previous:comparison['budget_config']=previous['budget_config']
                else:comparison.pop('budget_config',None)
                if 'model_settings' not in previous: comparison.pop('model_settings',None)
                if previous['input_digest'] != digest(comparison): raise Conflict('Idempotency key reused with different inputs')
                return previous
            current = db.execute('SELECT revision FROM projects WHERE id=?', (project_id,)).fetchone()
            if current and current[0] != revision: raise Conflict('Job revision is not current')
            db.execute('INSERT OR IGNORE INTO projects VALUES(?,?)', (project_id,revision))
            # New groups are metered without a local aggregate ceiling.
            db.execute('INSERT OR IGNORE INTO budget_groups VALUES(?,?,?)',
                       (group, canonical(numeric_limits), '{}'))
            self._charge(db, group, 'model_decisions', 1)
            body.update(job_id=uuid.uuid4().hex, input_digest=input_digest, attempt=1, created_at=time.time())
            db.execute('INSERT INTO jobs VALUES(?,?,?,?,?,?,?,?,?,?,?)',
                (body['job_id'],project_id,revision,key,canonical(body),'pending',None,None,None,None,time.time()))
            self._audit(db,'created',body)
        atomic_json(self.root/'jobs'/body['job_id']/'job.json',body)
        return body

    def get(self, job_id):
        with self.read_db() as db:
            row = db.execute('SELECT * FROM jobs WHERE id=?',(job_id,)).fetchone()
        if not row: raise KeyError(job_id)
        job = json.loads(row['body'])
        job.update(state=row['state'],owner=row['owner'],lease_token=row['lease'],lease_expires=row['expires'])
        if row['result']: job['result'] = json.loads(row['result'])
        return job

    def list(self, state=None, project=None):
        clauses=[];params=[]
        if state is not None:clauses.append('state=?');params.append(state)
        if project is not None:clauses.append('project=?');params.append(project)
        with self.read_db() as db:
            rows = db.execute('SELECT * FROM jobs '+('WHERE '+' AND '.join(clauses)+' ' if clauses else '')+'ORDER BY created',params).fetchall()
        jobs=[]
        for row in rows:
            job=json.loads(row['body'])
            job.update(state=row['state'],owner=row['owner'],lease_token=row['lease'],lease_expires=row['expires'])
            if row['result']:job['result']=json.loads(row['result'])
            jobs.append(job)
        return jobs

    def claim(self, job_id, worker='current-codex-session', lease_seconds=900):
        if not 0 < lease_seconds <= 7200: raise ValueError('Lease must be in (0,7200] seconds')
        now = time.time()
        with self.db() as db:
            row = db.execute('SELECT * FROM jobs WHERE id=?',(job_id,)).fetchone()
            if not row: raise KeyError(job_id)
            if row['state'] == 'completed': return json.loads(row['body']) | {'state':'completed','result':json.loads(row['result'])}
            if row['state'] not in {'pending','claimed'}:raise Conflict('Job is archived or otherwise not claimable')
            if row['state'] == 'claimed' and row['expires'] > now: raise Conflict('Job already leased')
            if row['state']=='claimed':
                body=json.loads(row['body']);body['attempt']+=1
                db.execute('UPDATE jobs SET body=? WHERE id=?',(canonical(body),job_id))
            current = db.execute('SELECT revision FROM projects WHERE id=?',(row['project'],)).fetchone()[0]
            if current != row['revision']: raise Conflict('Stale job cannot be claimed')
            token = uuid.uuid4().hex
            db.execute('UPDATE jobs SET state=?,owner=?,lease=?,expires=? WHERE id=?',('claimed',worker,token,now+lease_seconds,job_id))
            self._audit(db,'claimed',{'job_id':job_id,'worker':worker})
        return self.get(job_id)

    def submit(self, job_id, result, lease_token=None, worker=None):
        with self.db() as db:
            row = db.execute('SELECT * FROM jobs WHERE id=?',(job_id,)).fetchone()
            if not row: raise KeyError(job_id)
            if row['result']:
                if json.loads(row['result']) == result: return json.loads(row['result'])
                raise Conflict('Conflicting duplicate result')
            job = json.loads(row['body'])
            if row['state'] != 'claimed' or row['lease'] != lease_token or row['expires'] < time.time():
                raise Conflict('Valid current lease required')
            if worker and worker != row['owner']: raise Conflict('Worker mismatch')
            if db.execute('SELECT revision FROM projects WHERE id=?',(row['project'],)).fetchone()[0] != row['revision']:
                raise Conflict('Stale revision result rejected')
            if result.get('job_id') != job_id or result.get('input_digest') != job['input_digest']:
                raise Conflict('Input identity mismatch')
            if result.get('status') not in {'completed','request_tools','need_user_decision','unable'}:
                raise ValueError('Invalid DecisionResult status')
            if result['status'] == 'completed':
                from jsonschema import validate
                validate(result.get('output'), job['output_schema'])
            if 'checks' in result or 'check_reports' in result: raise ValueError('Tool checks cannot be asserted by a model')
            db.execute('UPDATE jobs SET state=?,result=? WHERE id=?',('completed',canonical(result),job_id))
            self._audit(db,'submitted',{'job_id':job_id,'worker':row['owner'],'status':result['status']})
        atomic_json(self.root/'jobs'/job_id/'result.json',result)
        return result

    def wait(self, job_id, poll_seconds=1, timeout=None):
        deadline = None if timeout is None else time.monotonic() + timeout
        attempted = False
        busy_retries = 0
        last_busy = None
        while True:
            remaining = None if deadline is None else max(0., deadline-time.monotonic())
            if attempted and remaining == 0.:
                raise TimeoutError('Waiting for model; safe to resume '+job_id) from last_busy
            attempted = True
            try:
                # Retry only this fixed autocommit SELECT, including fetch/close.
                # A fresh query-only connection releases any failed read state;
                # no caller transaction, write, model request or tool is replayed.
                busy_timeout = .25 if remaining is None else min(.25, remaining)
                with closing(sqlite3.connect(self.db_path, timeout=busy_timeout,
                                             isolation_level=None)) as db:
                    db.execute('PRAGMA query_only=ON')
                    with closing(db.execute('SELECT state,result FROM jobs WHERE id=?',
                                            (job_id,))) as cursor:
                        row = cursor.fetchone()
            except sqlite3.OperationalError as exc:
                code = getattr(exc, 'sqlite_errorcode', None)
                if not isinstance(code, int) or (code & 0xff) not in (sqlite3.SQLITE_BUSY, sqlite3.SQLITE_LOCKED):
                    raise
                last_busy = exc
                delay = min(max(poll_seconds, .01) * (2 ** min(busy_retries, 6)), 1.)
                busy_retries += 1
            else:
                if not row:
                    raise KeyError(job_id)
                if row[0] == 'completed':
                    return json.loads(row[1])
                busy_retries = 0
                last_busy = None
                delay = poll_seconds
            # One deadline covers SQLite's busy handler and retry/poll sleeps.
            # timeout=None preserves the existing wait-until-result contract;
            # the outer stage/job timeout remains responsible for that lifetime.
            if deadline is not None:
                remaining = deadline-time.monotonic()
                if remaining <= 0.:
                    raise TimeoutError('Waiting for model; safe to resume '+job_id) from last_busy
                delay = min(delay, remaining)
            time.sleep(delay)

    def record_progress(self, branch, input_version, reason, evidence_signature, implementation_digest=''):
        # Stable across jobs and roles. A new job ID does not reset this counter.
        key = digest([branch,input_version,reason])
        evidence = digest([evidence_signature,implementation_digest])
        with self.db() as db:
            old = db.execute('SELECT * FROM failures WHERE key=?',(key,)).fetchone()
            count = old['count']+1 if old and old['evidence']==evidence else 1
            paused = count >= 3
            db.execute('INSERT INTO failures VALUES(?,?,?,?) ON CONFLICT(key) DO UPDATE SET count=excluded.count,evidence=excluded.evidence,paused=excluded.paused', (key,count,evidence,paused))
            self._audit(db,'branch_progress',{'branch':branch,'key':key,'count':count,'paused':paused})
        return {'key':key,'no_progress_count':count,'paused':paused}
