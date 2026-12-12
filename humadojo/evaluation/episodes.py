"""Incremental v2 episode index; immutable attempts and independent judgments.
Uses SQLite transactions, task-local identity and atomic content-addressed files.
Never calls models, starts simulations, kills owners, or modifies old v1 plans.
"""
from pathlib import Path
import hashlib,json,sqlite3,uuid,os,socket,time

FIELDS=('task_id','task_execution_fingerprint','instance_id','instance_initial_state_hash','model_fingerprint','executor_fingerprint','observation_action_protocol_fingerprint','relevant_simulation_fingerprint','evaluation_execution_rules_fingerprint')
VALID={'completed-valid','policy-failure'}
OUTCOMES=VALID|{'infra-failure','invalid-task','scoring-error','interrupted'}
def canonical(x):return json.dumps(x,ensure_ascii=False,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
def digest(x):return hashlib.sha256(canonical(x)).hexdigest()
def file_sha(path):
 h=hashlib.sha256()
 with Path(path).open('rb') as f:
  for data in iter(lambda:f.read(1024*1024),b''):h.update(data)
 return h.hexdigest()
def episode_key(identity):
 if set(identity)!=set(FIELDS):raise ValueError('Episode identity must have exactly the v2 dependency fields')
 if any(not isinstance(identity[k],str)or not identity[k]for k in FIELDS):raise ValueError('Empty/invalid identity')
 return digest({'schema_version':2,**identity})
def atomic_json(path,data):
 path=Path(path);path.parent.mkdir(parents=True,exist_ok=True);tmp=path.with_name(path.name+'.'+uuid.uuid4().hex+'.tmp')
 with tmp.open('xb')as f:f.write(canonical(data));f.flush();os.fsync(f.fileno())
 # Immutable destination, including concurrent writers; no overwrite.
 try:
  try:os.link(tmp,path)
  except FileExistsError:
   if path.read_bytes()!=canonical(data):raise ValueError('Conflicting immutable artifact: '+str(path))
 finally:tmp.unlink()

def owner_identity():
 stat=Path('/proc/self/stat').read_text().split(') ',1)[1].split()
 return dict(host=socket.gethostname(),pid=os.getpid(),process_start_ticks=stat[19])
class Store:
 def __init__(self,root):
  self.root=Path(root);self.root.mkdir(parents=True,exist_ok=True);self.db=sqlite3.connect(self.root/'index.sqlite3',timeout=30,isolation_level=None)
  self.db.execute('PRAGMA journal_mode=WAL');self.db.execute('PRAGMA foreign_keys=ON')
  self.db.executescript('''CREATE TABLE IF NOT EXISTS episodes(key TEXT PRIMARY KEY,identity TEXT NOT NULL);
CREATE TABLE IF NOT EXISTS attempts(id TEXT PRIMARY KEY,episode TEXT NOT NULL REFERENCES episodes(key),number INTEGER NOT NULL,status TEXT NOT NULL,owner TEXT NOT NULL,token TEXT NOT NULL,started REAL NOT NULL,finished REAL,receipt TEXT,UNIQUE(episode,number));
CREATE UNIQUE INDEX IF NOT EXISTS one_live_attempt ON attempts(episode) WHERE status='running';
CREATE TABLE IF NOT EXISTS judgments(key TEXT PRIMARY KEY,attempt TEXT NOT NULL REFERENCES attempts(id),receipt TEXT NOT NULL);''')
 def close(self):self.db.close()
 def lookup(self,identity):
  key=episode_key(identity)
  rows=self.db.execute("SELECT id,status,receipt FROM attempts WHERE episode=? AND status IN ('completed-valid','policy-failure') ORDER BY number",(key,)).fetchall()
  for r in rows:
   receipt=json.loads(r[2])
   # Select the first *intact* valid attempt, never the highest-scoring one.
   if all(Path(a['path']).is_file()and file_sha(a['path'])==a['sha256']for a in receipt['artifacts']):
    return dict(attempt_id=r[0],status=r[1],receipt=receipt)
  return None
 def plan(self,identities,force_rerun=False):
  seen=set();result=[]
  for identity in identities:
   key=episode_key(identity)
   if key in seen:continue
   seen.add(key);hit=self.lookup(identity)
   result.append(dict(episode_key=key,identity=identity,action='skip-valid-completed'if hit and not force_rerun else 'run',cached_attempt=hit['attempt_id']if hit else None))
  return result
 def claim(self,identity,force_rerun=False):
  key=episode_key(identity);self.db.execute('BEGIN IMMEDIATE')
  try:
   hit=self.lookup(identity)
   if hit and not force_rerun:
    result={**hit,'status':'cached','outcome':hit['status']};self.db.execute('COMMIT');return result
   live=self.db.execute("SELECT id,owner FROM attempts WHERE episode=? AND status='running'",(key,)).fetchone()
   if live:self.db.execute('COMMIT');return dict(status='busy',attempt_id=live[0],owner=json.loads(live[1]))
   self.db.execute('INSERT OR IGNORE INTO episodes VALUES (?,?)',(key,canonical(identity).decode()))
   number=self.db.execute('SELECT COALESCE(MAX(number),0)+1 FROM attempts WHERE episode=?',(key,)).fetchone()[0]
   aid=uuid.uuid4().hex;token=uuid.uuid4().hex;owner=owner_identity();self.db.execute('INSERT INTO attempts VALUES (?,?,?,?,?,?,?,?,?)',(aid,key,number,'running',canonical(owner).decode(),token,time.time(),None,None));self.db.execute('COMMIT')
   return dict(status='claimed',attempt_id=aid,token=token,number=number,episode_key=key,owner=owner)
  except BaseException:
   if self.db.in_transaction:self.db.execute('ROLLBACK')
   raise
 def finish(self,claim,status,artifacts,termination_reason,*,trajectory_complete=False,record_count=0):
  if status not in OUTCOMES:raise ValueError('Unknown outcome')
  if not termination_reason:raise ValueError('Missing termination reason')
  if status in VALID and (not trajectory_complete or record_count<2 or not artifacts):raise ValueError('Incomplete trajectory is not cacheable')
  entries=[]
  for path in artifacts:
   p=Path(path).resolve()
   if not p.is_file()or p.stat().st_size==0:raise ValueError('Missing/empty artifact')
   entries.append(dict(path=str(p),sha256=file_sha(p),bytes=p.stat().st_size))
  receipt=dict(attempt_id=claim['attempt_id'],status=status,termination_reason=termination_reason,trajectory_complete=trajectory_complete,record_count=record_count,artifacts=entries,finished_utc_epoch=time.time(),selection_policy='first valid attempt; force-reruns retain all histories, no best-of selection')
  self.db.execute('BEGIN IMMEDIATE')
  try:
   row=self.db.execute('SELECT status,token,episode FROM attempts WHERE id=?',(claim['attempt_id'],)).fetchone()
   if not row or row[0]!='running'or row[1]!=claim['token']:raise ValueError('Wrong owner or immutable completed attempt')
   dest=self.root/'episodes'/row[2]/'attempts'/claim['attempt_id']/'receipt.json'
   # Recover a process crash between the durable file and SQLite commit.
   if dest.exists():
    saved=json.loads(dest.read_text());core=lambda x:{k:v for k,v in x.items()if k!='finished_utc_epoch'}
    if core(saved)!=core(receipt):raise ValueError('Conflicting uncommitted receipt')
    receipt=saved
   atomic_json(dest,receipt)
   self.db.execute('UPDATE attempts SET status=?,finished=?,receipt=? WHERE id=?',(status,receipt['finished_utc_epoch'],canonical(receipt).decode(),claim['attempt_id']));self.db.execute('COMMIT')
  except BaseException:
   if self.db.in_transaction:self.db.execute('ROLLBACK')
   raise
  return receipt
 def judgment(self,attempt_id,judge_hash,metric_schema,parameters,result,required_record_fields,available_record_fields):
  if not set(required_record_fields)<=set(available_record_fields):raise ValueError('Trace insufficient: affected episode requires a new run')
  row=self.db.execute('SELECT receipt,status FROM attempts WHERE id=?',(attempt_id,)).fetchone()
  if not row or row[1]not in VALID:raise ValueError('Only a complete valid episode can be rejudged')
  receipt=json.loads(row[0])
  for a in receipt['artifacts']:
   if not Path(a['path']).is_file()or file_sha(a['path'])!=a['sha256']:raise ValueError('Episode artifacts no longer match')
  key=digest(dict(episode_record_hash=digest(receipt),judge_version_hash=judge_hash,metric_schema_version=metric_schema,offline_score_parameters=parameters))
  record=dict(key=key,attempt_id=attempt_id,judge_hash=judge_hash,metric_schema=metric_schema,parameters=parameters,result=result,model_calls_added=0,simulation_steps_added=0)
  self.db.execute('BEGIN IMMEDIATE')
  try:
   old=self.db.execute('SELECT receipt FROM judgments WHERE key=?',(key,)).fetchone()
   if old:
    if json.loads(old[0])!=record:raise ValueError('Conflicting judgment for immutable identity')
    self.db.execute('COMMIT');return json.loads(old[0])
   atomic_json(self.root/'judgments'/key/'result.json',record)
   self.db.execute('INSERT INTO judgments VALUES (?,?,?)',(key,attempt_id,canonical(record).decode()));self.db.execute('COMMIT')
  except BaseException:
   if self.db.in_transaction:self.db.execute('ROLLBACK')
   raise
  return record
 def recover_dead_local_owner(self,attempt_id):
  """Reconcile an orphan receipt or mark a verifiably dead local attempt.
  No timeout guesses, process signals, or takeover of a remote owner.
  """
  self.db.execute('BEGIN IMMEDIATE')
  try:
   row=self.db.execute('SELECT status,owner,episode FROM attempts WHERE id=?',(attempt_id,)).fetchone()
   if not row or row[0]!='running':raise ValueError('Attempt is not running')
   owner=json.loads(row[1])
   if owner['host']!=socket.gethostname():raise ValueError('Cannot determine remote owner liveness')
   proc=Path('/proc')/str(owner['pid'])/'stat'
   if proc.exists():
    stat=proc.read_text().split(') ',1)[1].split()
    if stat[19]==owner['process_start_ticks']and stat[0]!='Z':raise ValueError('Owner is alive; no takeover')
   dest=self.root/'episodes'/row[2]/'attempts'/attempt_id/'receipt.json'
   if dest.exists():
    receipt=json.loads(dest.read_text())
    if receipt['attempt_id']!=attempt_id or receipt['status']not in OUTCOMES:raise ValueError('Invalid orphan receipt')
   else:
    receipt=dict(attempt_id=attempt_id,status='interrupted',termination_reason='verified_local_owner_exit',trajectory_complete=False,record_count=0,artifacts=[],finished_utc_epoch=time.time())
    atomic_json(dest,receipt)
   self.db.execute('UPDATE attempts SET status=?,finished=?,receipt=? WHERE id=?',(receipt['status'],receipt['finished_utc_epoch'],canonical(receipt).decode(),attempt_id));self.db.execute('COMMIT')
   return receipt
  except BaseException:
   if self.db.in_transaction:self.db.execute('ROLLBACK')
   raise
