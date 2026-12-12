"""Durable batch receipts over the existing compiler/tool runner; no new evaluator."""
import json,threading,time,os
from pathlib import Path
from .jobs import atomic_json,Conflict,digest
from .store import ProjectStore,identifier

_lock=threading.RLock()
class BatchRuns:
    def __init__(self,root,registry):
        self.root=Path(root);self.store=ProjectStore(root);self.registry=registry;self.threads=[]
    def launch(self,record):
        thread=threading.Thread(target=self._run,args=(record,),daemon=True)
        self.threads.append(thread);thread.start()
    def wait_idle(self):
        for thread in self.threads:thread.join()
    def path(self,bid):identifier(bid);return self.root/'batches'/(bid+'.json')
    def list(self,project):
        rows=[]
        with _lock:
            for path in sorted((self.root/'batches').glob('*.json')):
                record=json.loads(path.read_text())
                if record.get('project')!=project:continue
                if record['state']=='running':
                    try:os.kill(record['owner_pid'],0)
                    except ProcessLookupError:
                        record.update(state='interrupted',diagnostic='服务进程已停止；保留已完成回合，不自动重跑未完成回合。')
                        for item in record['items']:
                            key=item.get('effect_key')
                            if item['state']=='running' and key:
                                with self.store.jobs.db() as db:row=db.execute('SELECT result FROM effects WHERE id=?',(key,)).fetchone()
                                if row and row[0]:self.record_result(item,json.loads(row[0]))
                        atomic_json(path,record)
                    except PermissionError:pass
                rows.append(self.summary(record))
        return rows
    @staticmethod
    def record_result(item,result):
        output=result.get('output',{});episodes=output.get('native_summary',{}).get('episodes',[])
        item.update(state='completed' if episodes else 'not_evaluated',started_episodes=len(episodes),success=output.get('task_success'),report=result,finished_at=time.time())
    def summary(self,record):
        record=dict(record);completed=[i for i in record['items'] if i.get('state')=='completed' and i.get('started_episodes',0)>0]
        successes=sum(i.get('success') is True for i in completed)
        record['statistics']={'executed':len(completed),'successes':successes,'success_rate':successes/len(completed) if completed else None,
                              'not_evaluated':len(record['items'])-len(completed)}
        return record
    def start(self,data):
        project=data['project'];bid=data['call_id'];path=self.path(bid)
        cases=data['case_ids'];seeds=data['seeds'];video=data.get('record_video_first',False)
        if not isinstance(cases,list) or not 1<=len(cases)<=8 or len(set(cases))!=len(cases):raise ValueError('请选择1–8个不同任务')
        if not isinstance(seeds,list) or not 1<=len(seeds)<=8 or any(type(s) is not int or not 0<=s<2**31 for s in seeds):raise ValueError('seed 必须是1–8个非负整数')
        if len(cases)*len(seeds)>20 or type(video) is not bool:raise ValueError('本批回合数或录像设置不合法')
        signature=digest([project,cases,seeds,video,data['revision']])
        with _lock:
            if path.exists():
                old=json.loads(path.read_text())
                if old['signature']!=signature:raise Conflict('同一批次编号不能改变任务或seed')
                return self.summary(old)
            if any(r['state']=='running' for r in self.list(project)):raise Conflict('本项目已有正在执行的批次')
            snap=self.store.get(project)
            if snap['revision']!=data['revision']:raise Conflict('项目已更新，请重新查看批量计划')
            for aid in cases:
                if snap['artifacts'].get(aid,{}).get('type')!='TaskSpec':raise ValueError('选择不存在的任务')
            refs=[{k:a[k] for k in ('id','version','content_hash')} for a in snap['artifacts'].values() if a['type'] not in ('RunManifest','CheckReport')]
            record={'id':bid,'project':project,'signature':signature,'input_revision':snap['revision'],'input_refs':refs,'created_at':time.time(),
                    'state':'running','owner_pid':os.getpid(),'items':[{'case_id':case,'seed':seed,'record_video':video and n==0,'state':'queued'} for n,(case,seed) in enumerate((c,s) for c in cases for s in seeds)]}
            atomic_json(path,record)
            self.launch(record)
            return self.summary(record)
    def retry_unfinished(self,data):
        if data.get('explicit') is not True:raise ValueError('请明确重试未完成回合')
        path=self.path(data['batch_id'])
        with _lock:
            record=json.loads(path.read_text())
            if record['project']!=data['project']:raise Conflict('批次属于另一项目')
            if record['state']=='running':return self.summary(record)
            if any(r['state']=='running' for r in self.list(record['project'])):raise Conflict('项目已有正在执行的批次')
            pending=[i for i in record['items'] if i['state']!='completed']
            if not pending:return self.summary(record)
            for item in pending:
                item.setdefault('attempts',[]).append({k:v for k,v in item.items() if k!='attempts'})
                item['attempt']=item.get('attempt',0)+1;item['state']='queued'
                for key in ('report','success','started_episodes','effect_key','diagnostic','finished_at'):item.pop(key,None)
            record.update(state='running',owner_pid=os.getpid());record.pop('diagnostic',None)
            atomic_json(path,record);self.launch(record)
            return self.summary(record)
    def _run(self,record):
        path=self.path(record['id']);project=record['project']
        try:
            for n,item in enumerate(record['items']):
                if item['state']=='completed':continue
                suffix=str(n)+(':attempt:'+str(item['attempt']) if item.get('attempt') else '')
                snap=self.store.get(project)
                if any(any(snap['artifacts'].get(r['id'],{}).get(k)!=r[k] for k in ('version','content_hash')) for r in record['input_refs']):raise Conflict('批次输入已变化；尚未执行的回合保留为未评测')
                item.update(state='preparing');atomic_json(path,record)
                compiled=self.registry.execute({'id':record['id']+':compile:'+suffix,'name':'project.compile','arguments':{'case_id':item['case_id']}},project=project,revision=snap['revision'])
                if compiled['job_status']!='completed' or not compiled['output'].get('request'):
                    item.update(state='not_evaluated',diagnostic=compiled);continue
                request=compiled['output']['request'];request.update(seed=item['seed'],record_video=item['record_video'],episodes=1,episode_modes=['reference']);request.pop('reserved_simulation_seconds',None)
                item.update(state='running',effect_key=digest([project,snap['revision'],record['id']+':run:'+suffix]));atomic_json(path,record)
                result=self.registry.execute({'id':record['id']+':run:'+suffix,'name':'backend.run','arguments':request},project=project,revision=snap['revision'])
                self.record_result(item,result);atomic_json(path,record)
            record['state']='completed'
        except Exception as exc:record.update(state='blocked',diagnostic=str(exc))
        finally:atomic_json(path,record)
