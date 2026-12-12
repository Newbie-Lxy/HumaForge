"""Append-only recovery execution metering, shared across projects.

Legacy reservations are never refunded or relabeled. A routed group uses this
allowance for *execution*, while old queue charges remain historical evidence.
Unknown interrupted execution keeps its reservation until evidence settles it.
"""
import json
import math
import time
import uuid
from .jobs import JobStore, Conflict, canonical


class RecoveryBudget:
    def __init__(self, workspace):
        self.store = JobStore(workspace)
        with self.store.db() as db:
            db.executescript('''
            CREATE TABLE IF NOT EXISTS recovery_authorizations(id TEXT PRIMARY KEY, body TEXT);
            CREATE TABLE IF NOT EXISTS recovery_groups(group_id TEXT PRIMARY KEY, authorization TEXT);
            CREATE TABLE IF NOT EXISTS recovery_supplements(id TEXT PRIMARY KEY, authorization TEXT, body TEXT);
            CREATE TABLE IF NOT EXISTS recovery_executions(id TEXT PRIMARY KEY, authorization TEXT,
              kind TEXT, state TEXT, reserved_seconds REAL, actual_seconds REAL, body TEXT);
            ''')

    def authorize(self, identifier, limits, source, groups):
        if not set(limits) <= {'model_requests', 'robot_episodes', 'asset_checks', 'simulation_seconds'}:
            raise ValueError('Unknown legacy recovery counter')
        if any(type(v) not in (int, float) or not math.isfinite(v) or v < 0 for v in limits.values()):
            raise ValueError('Finite nonnegative limits required')
        body = {'limits': {}, 'historical_requested_limits': limits, 'source': source,
                'quota_policy': 'metering_only'}
        with self.store.db() as db:
            prior = db.execute('SELECT body FROM recovery_authorizations WHERE id=?', (identifier,)).fetchone()
            if prior:
                previous = json.loads(prior[0])
                if (previous.get('source') != source or
                        previous.get('historical_requested_limits', previous.get('limits')) != limits):
                    raise Conflict('Authorization provenance is immutable')
            db.execute('INSERT OR IGNORE INTO recovery_authorizations VALUES(?,?)', (identifier, canonical(body)))
            for group in groups:
                old = db.execute('SELECT authorization FROM recovery_groups WHERE group_id=?', (group,)).fetchone()
                if old and old[0] != identifier:
                    raise Conflict('Group already uses another authorization')
                db.execute('INSERT OR IGNORE INTO recovery_groups VALUES(?,?)', (group, identifier))
            self.store._audit(db, 'recovery_authorization', {'id': identifier, **body, 'groups': groups})

    def supplement(self, identifier, amendment_id, extra, source):
        """Append a separately authorized allowance; never rewrite old limits/usage.

        Caller must have explicit new user authorization. This is not called by
        workers, retries, the browser, or resource exhaustion handling.
        """
        kinds={'model_requests','robot_episodes','asset_checks','simulation_seconds'}
        if not source or not extra or not set(extra)<=kinds or any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in extra.values()):raise ValueError('Explicit source and finite positive additions required')
        if any(k!='simulation_seconds' and type(v) is not int for k,v in extra.items()):raise ValueError('Execution additions must be integer counts')
        body={'extra':extra,'source':source}
        with self.store.db() as db:
            if not db.execute('SELECT 1 FROM recovery_authorizations WHERE id=?',(identifier,)).fetchone():raise KeyError(identifier)
            old=db.execute('SELECT authorization,body FROM recovery_supplements WHERE id=?',(amendment_id,)).fetchone()
            if old and (old[0]!=identifier or json.loads(old[1])!=body):raise Conflict('Supplement is immutable')
            db.execute('INSERT OR IGNORE INTO recovery_supplements VALUES(?,?,?)',(amendment_id,identifier,canonical(body)))
            if not old:self.store._audit(db,'recovery_supplement',{'id':amendment_id,'authorization':identifier,**body})

    @staticmethod
    def effective_limits(db,identifier,base):
        return {}

    def for_group(self, group):
        with self.store.db() as db:
            row = db.execute('SELECT authorization FROM recovery_groups WHERE group_id=?', (group,)).fetchone()
        return row[0] if row else None

    def begin(self, group, kind, *, seconds=0, context=None, started=True):
        if kind not in ('model_requests', 'robot_episodes', 'asset_checks'):
            raise ValueError('Unknown recovery resource')
        if type(seconds) not in (int, float) or not math.isfinite(seconds) or seconds < 0:
            raise ValueError('Invalid simulation duration')
        with self.store.db() as db:
            route = db.execute('SELECT authorization FROM recovery_groups WHERE group_id=?', (group,)).fetchone()
            if not route:
                return None
            identifier = route[0]
            rows = list(db.execute('SELECT * FROM recovery_executions WHERE authorization=?', (identifier,)))
            # One model and one physical operation at a time for this authorization.
            family = ('model_requests',) if kind == 'model_requests' else ('robot_episodes', 'asset_checks')
            if any(r['kind'] in family and r['state'] in ('reserved', 'started') for r in rows):
                raise Conflict('Recovery resource already in use; inspect its durable execution before retry')
            token = uuid.uuid4().hex
            body = {'group': group, 'context': context or {}, 'created_at': time.time()}
            db.execute('INSERT INTO recovery_executions VALUES(?,?,?,?,?,?,?)',
                       (token, identifier, kind, 'started' if started else 'reserved', seconds, None, canonical(body)))
            self.store._audit(db, 'recovery_execution_begin', {'id': token, 'authorization': identifier, 'kind': kind, **body})
            return token

    def settle(self, token, *, seconds=None, outcome='completed'):
        if token is None:
            return
        if outcome not in ('completed', 'failed', 'cancelled_before_start'):
            raise ValueError('Invalid outcome')
        if seconds is not None and (type(seconds) not in (int, float) or not math.isfinite(seconds) or seconds < 0):
            raise ValueError('Invalid measured seconds')
        with self.store.db() as db:
            row = db.execute('SELECT * FROM recovery_executions WHERE id=?', (token,)).fetchone()
            if not row or row['state'] not in ('reserved', 'started'):
                raise Conflict('Execution not open')
            if outcome == 'cancelled_before_start' and row['state'] != 'reserved':
                raise Conflict('Cannot cancel consumed execution')
            db.execute('UPDATE recovery_executions SET state=?,actual_seconds=? WHERE id=?', (outcome, seconds, token))
            self.store._audit(db, 'recovery_execution_settled', {'id': token, 'outcome': outcome, 'actual_seconds': seconds})

    def report(self, identifier):
        with self.store.db() as db:
            body = json.loads(db.execute('SELECT body FROM recovery_authorizations WHERE id=?', (identifier,)).fetchone()[0])
            body['original_limits']=dict(body.get('historical_requested_limits', body['limits']))
            body['limits']=self.effective_limits(db,identifier,body['limits'])
            body['supplements']=[{'id':r[0],**json.loads(r[1])} for r in db.execute('SELECT id,body FROM recovery_supplements WHERE authorization=?',(identifier,))]
            rows = [dict(r) for r in db.execute('SELECT * FROM recovery_executions WHERE authorization=?', (identifier,))]
        return {'authorization': identifier, **body, 'executions': rows,
                'usage': {k: sum(r['kind'] == k and r['state'] != 'cancelled_before_start' for r in rows) for k in ('model_requests', 'robot_episodes', 'asset_checks')},
                'actual_simulation_seconds': sum(r['actual_seconds'] or 0 for r in rows),
                'unsettled_or_unknown_seconds': sum(r['reserved_seconds'] for r in rows if r['actual_seconds'] is None and r['state'] != 'cancelled_before_start')}


def routed(db, group):
    exists = db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='recovery_groups'").fetchone()
    return bool(exists and db.execute('SELECT 1 FROM recovery_groups WHERE group_id=?', (group,)).fetchone())
