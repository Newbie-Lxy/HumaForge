"""Local resource index and annotations. No model calls; immutable sources retained."""
import json,time
from .store import ProjectStore
from .jobs import Conflict

KINDS={'AssetBundle'}
class Library:
    def __init__(self,root):
        self.store=ProjectStore(root);self.jobs=self.store.jobs
        with self.jobs.db() as db:db.executescript('''CREATE TABLE IF NOT EXISTS chat_archive(project TEXT PRIMARY KEY,archived_at REAL);
            CREATE TABLE IF NOT EXISTS resource_notes(resource TEXT PRIMARY KEY,label TEXT,description TEXT,tags TEXT);
            CREATE TABLE IF NOT EXISTS resource_withdrawn(resource TEXT PRIMARY KEY,withdrawn_at REAL);''')
    def archive(self,project,archived):
        self.store.get(project)
        if type(archived) is not bool:raise ValueError('明确指定移入回收站或恢复')
        if archived:
            with self.jobs.db() as db:
                if db.execute("SELECT 1 FROM jobs WHERE (project=? OR json_extract(body,'$.budget_group')=?) AND state IN ('pending','claimed') LIMIT 1",(project,project)).fetchone():
                    raise Conflict('项目仍有等待或执行中的工作，请在工作结束后移入回收站')
            for p in (self.jobs.root/'builds').glob('*/build.json'):
                b=json.loads(p.read_text())
                if b.get('project')==project and b.get('state') in ('assets_pending','scene_pending','ready_to_import'):raise Conflict('构建仍在运行，请先到达检查点')
            for p in (self.jobs.root/'console_runs').glob('*.json'):
                r=json.loads(p.read_text())
                if r.get('project')==project and r.get('state')=='running':raise Conflict('试运行仍在执行')
        with self.jobs.db() as db:
            if archived:db.execute('INSERT OR REPLACE INTO chat_archive VALUES(?,?)',(project,time.time()))
            else:db.execute('DELETE FROM chat_archive WHERE project=?',(project,))
        return {'project':project,'archived':archived,'data_deleted':False}
    def archived(self):
        with self.jobs.db() as db:return {r[0]:r[1] for r in db.execute('SELECT * FROM chat_archive')}
    def items(self,query='',include_withdrawn=False):
        with self.jobs.db() as db:
            projects=[r[0] for r in db.execute('SELECT project FROM snapshots GROUP BY project ORDER BY MIN(rowid)')]
            notes={r['resource']:dict(r) for r in db.execute('SELECT * FROM resource_notes')}
        with self.jobs.db() as db:
            withdrawn={r[0]:r[1] for r in db.execute('SELECT * FROM resource_withdrawn')}
        rows=[]
        for project in projects:
            snap=self.store.get(project)
            for aid,art in snap['artifacts'].items():
                if art['type'] not in KINDS:continue
                rid=project+':'+aid;content=self.store.read_blob(art['content_hash']);note=notes.get(rid,{})
                # Withdrawal filters after source deduplication, including imported aliases.
                source=content.get('source') or content.get('runtime_asset') or {}
                label=object_label(content)
                row={'withdrawn':rid in withdrawn,'id':rid,'project':project,'artifact_id':aid,'type':art['type'],'version':art['version'],
                    'hash':art['content_hash'],'freshness':art.get('freshness'),'label':note.get('label') or label,
                    'description':note.get('description') or content.get('description') or content.get('instruction') or '',
                    'tags':json.loads(note.get('tags','[]')),'source':content.get('source') or content.get('resource_provenance') or content.get('runtime_asset') or {},
                    'dimensions_m':content.get('dimensions_m'),'coordinate_scope':content.get('inspection',{}).get('up_axis','来源详情中查看'),'license':content.get('resource_provenance',{}).get('provenance',{}).get('license','未知；不根据代码仓库推断资产许可'),'verification':content.get('acceptance_scope') or content.get('resource_provenance',{}).get('verification_scope') or '来源与已存规格；不能据此推断新任务成功'}
                preview=self.jobs.root/'previews'/(art['content_hash']+'.json')
                if preview.exists():row['preview']=json.loads(preview.read_text())
                row['origin_label']={'artisan':'Artisan 原生生成','robolab':'RoboLab 本地资源'}.get(content.get('provider'),'已有本地资产')
                row['verification_summary']='原生资产检查已通过；新任务仍需试跑' if content.get('native_acceptance',{}).get('status')=='accepted_asset' else ('本地源文件已核对；适用性按任务检查' if content.get('provider')=='robolab' else '历史记录已保存；适用范围见详情')
                rows.append(row)
        unique={}
        for row in rows:
            source=row['source'];key=source.get('sha256') or source.get('source_urdf_sha256') or row['hash']
            if key not in unique:unique[key]={**row,'aliases':[]}
            else:unique[key]['aliases'].append({'project':row['project'],'artifact_id':row['artifact_id'],'version':row['version'],'hash':row['hash']})
        return [row for row in unique.values() if (include_withdrawn or not row['withdrawn']) and (not query or query.casefold() in json.dumps(row,ensure_ascii=False).casefold())]
    def annotate(self,rid,label,description,tags):
        if not any(r['id']==rid for r in self.items(include_withdrawn=True)):raise ValueError('资源不存在')
        if not isinstance(label,str) or len(label)>120 or not isinstance(description,str) or len(description)>4000:raise ValueError('资源名称或描述过长')
        if not isinstance(tags,list) or len(tags)>20 or any(not isinstance(t,str) or len(t)>60 for t in tags):raise ValueError('标签不合法')
        with self.jobs.db() as db:db.execute('INSERT OR REPLACE INTO resource_notes VALUES(?,?,?,?)',(rid,label,description,json.dumps(tags,ensure_ascii=False)))
        return {'id':rid,'saved':True,'source_changed':False}

    def withdraw(self,rid,withdrawn):
        if type(withdrawn) is not bool:raise ValueError('明确指定撤下或恢复')
        if not any(r['id']==rid for r in self.items(include_withdrawn=True)):raise ValueError('物体不存在')
        with self.jobs.db() as db:
            if withdrawn:db.execute('INSERT OR REPLACE INTO resource_withdrawn VALUES(?,?)',(rid,time.time()))
            else:db.execute('DELETE FROM resource_withdrawn WHERE resource=?',(rid,))
        return {'id':rid,'withdrawn':withdrawn,'data_deleted':False,'historical_references_unchanged':True}

    def reuse(self,rid,version,content_hash,project,base_revision,artifact_id):
        from .store import identifier
        identifier(artifact_id)
        row=next((r for r in self.items() if r['id']==rid),None)
        if not row or row['version']!=version or row['hash']!=content_hash:
            raise Conflict('所选资产版本已变化或已撤下，请重新选择')
        snap=self.store.get(project)
        if artifact_id in snap['artifacts']:raise Conflict('目标 ID 已存在，请保留现有资产并使用新 ID')
        body=self.store.read_blob(content_hash)
        # All file references stay immutable; provenance is kept in the producer.
        return self.store.commit(project,base_revision,[{'id':artifact_id,'type':'AssetBundle','content':body}],
            {'kind':'tool','name':'library.reuse','source_project':row['project'],
             'source_artifact':row['artifact_id'],'source_version':version,'source_hash':content_hash},
            reason='Researcher selected exact library asset; no geometry regenerated')


def object_label(content):
    # Derive category from actual link names; never infer an unmeasured material.
    if content.get('name') or content.get('label'):
        label=content.get('name') or content.get('label')
        if content.get('runtime_asset',{}).get('format')=='native_usd':label=label.replace('（橡木外观）','')
        return label
    links=(' '.join(str(x.get('source_link','')) for x in content.get('links',[]))+' '+str(content.get('asset_kind',''))+' '+str(content.get('runtime_asset',{}).get('asset_id',''))).lower()
    if 'mug' in links or 'cup' in links:return '把手杯'
    if 'table' in links:return '长方形桌子'
    if 'cabinet' in links or 'door' in links:return '带门柜体'
    return '可交互物体'
