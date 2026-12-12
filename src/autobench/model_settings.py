"""Local stage-specific Codex CLI settings, frozen into jobs before execution.

Only whitelisted public model metadata is read from the CLI cache. No login,
network request, credential file, or model invocation is performed here.
"""
from __future__ import annotations
import copy
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import time
import tomllib
from autobench.jobs import atomic_json, canonical, Conflict

STAGES = {'default':'所有阶段默认','research_chat':'研究对话','intent':'需求理解与修改',
          'scene_resources':'场景与资源','task':'任务设计','scoring_validation':'评分与验证',
          'review':'独立审查','artisan.*':'Artisan 全部内部阶段','artisan.design':'Artisan 设计',
          'artisan.coding':'Artisan 编程','artisan.review':'Artisan 审查','artisan.generic':'Artisan 其他内部调用',
          'artisan.reference_review':'Artisan 独立图文审查',
          'scenesmith.*':'SceneSmith 全部内部阶段','scenesmith.internal':'SceneSmith 内部模型'}
MODEL_PATTERN = re.compile(r'[A-Za-z0-9][A-Za-z0-9._/-]{0,127}\Z')
EFFORTS = {'none','minimal','low','medium','high','xhigh','max','ultra'}
DEFAULT = {'model':None,'reasoning_effort':None}


def validate_selection(value, catalog=None):
    if not isinstance(value,dict) or set(value)-{'model','reasoning_effort'}:
        raise ValueError('Model setting requires only model and reasoning_effort')
    model=value.get('model');effort=value.get('reasoning_effort')
    if model is not None and (not isinstance(model,str) or not MODEL_PATTERN.fullmatch(model)):
        raise ValueError('Use an exact model identifier, not a label, flag or command')
    if effort is not None and (not isinstance(effort,str) or effort not in EFFORTS):
        raise ValueError('Invalid reasoning effort')
    if effort is not None and model is None:
        raise ValueError('Choose an explicit model before setting its reasoning effort')
    if model is not None and catalog is not None:
        advertised=next((m for m in catalog['models'] if m['id']==model),None)
        if advertised is None:raise ValueError('Model ID is not present in the local CLI model catalog')
        if effort is not None and effort not in advertised['reasoning_efforts']:
            raise ValueError('Reasoning effort is not advertised for the selected model')
    return {'model':model,'reasoning_effort':effort}


class ModelSettings:
    def __init__(self,workspace,cache_path=None,config_path=None):
        self.root=Path(workspace).resolve();self.root.mkdir(parents=True,exist_ok=True)
        self.path=self.root/'model_settings.json';self.lock=self.root/'model_settings.lock'
        home=Path(os.environ.get('CODEX_HOME',str(Path.home()/'.codex')))
        self.cache_path=Path(cache_path) if cache_path is not None else home/'models_cache.json'
        self.config_path=Path(config_path) if config_path is not None else home/'config.toml'

    def catalog(self):
        result={'source':'local_codex_models_cache','status':'unavailable','models':[],
                'fetched_at':None,'client_version':None,'sha256':None,
                'live_availability_verified':False}
        try:raw=json.loads(self.cache_path.read_text())
        except (OSError,ValueError):return result
        if not isinstance(raw,dict) or not isinstance(raw.get('models'),list):return result
        for item in raw['models']:
            if not isinstance(item,dict) or item.get('visibility')!='list':continue
            slug=item.get('slug')
            if not isinstance(slug,str) or not MODEL_PATTERN.fullmatch(slug):continue
            efforts=[e['effort'] for e in item.get('supported_reasoning_levels',[])
                     if isinstance(e,dict) and e.get('effort') in EFFORTS]
            label=item.get('display_name');default=item.get('default_reasoning_level')
            result['models'].append({'id':slug,'label':label if isinstance(label,str) else slug,
                 'reasoning_efforts':list(dict.fromkeys(efforts)),
                 'default_reasoning_effort':default if default in efforts else None})
        result.update(status='available' if result['models'] else 'empty',
                      fetched_at=raw.get('fetched_at') if isinstance(raw.get('fetched_at'),str) else None,
                      client_version=raw.get('client_version') if isinstance(raw.get('client_version'),str) else None)
        result['sha256']=hashlib.sha256(canonical(result['models']).encode()).hexdigest()
        return result

    def default_observation(self):
        result={'requested_default':True,'model_returned':None,'reasoning_effort_returned':None,
                'model_identity_status':'unknown','user_config_applied':False,
                'note':'CLI default is retained with --ignore-user-config. Cached model priority and user config do not prove the actual model used.'}
        try:raw=tomllib.loads(self.config_path.read_text())
        except (OSError,ValueError):return result
        model=raw.get('model');effort=raw.get('model_reasoning_effort')
        result['ignored_user_config']={'model':model if isinstance(model,str) and MODEL_PATTERN.fullmatch(model) else None,
                                      'reasoning_effort':effort if isinstance(effort,str) and effort in EFFORTS else None}
        return result

    def _read(self):
        if not self.path.exists():return {'schema_version':1,'revision':0,'stages':{'default':copy.deepcopy(DEFAULT)},'updated_at':None}
        saved=json.loads(self.path.read_text())
        if saved.get('schema_version')!=1 or type(saved.get('revision')) is not int or not isinstance(saved.get('stages'),dict):
            raise ValueError('Invalid persisted model settings')
        for stage,value in saved['stages'].items():
            if stage not in STAGES:raise ValueError('Invalid persisted model stage')
            validate_selection(value)
        return saved

    def _resolve(self,role,saved,catalog):
        stage='research_chat' if role in ('conversation','research_chat') else role
        if not isinstance(stage,str):raise ValueError('Role must be a string')
        candidates=[stage]
        if stage=='artisan.reference_review':candidates.append('artisan.review')
        if stage.startswith('artisan.'):candidates.append('artisan.*')
        if stage.startswith('scenesmith.'):candidates.append('scenesmith.*')
        candidates.append('default')
        matched=next((key for key in candidates if key in saved['stages']),'default')
        selection=copy.deepcopy(saved['stages'].get(matched,DEFAULT))
        return {'stage':stage,**selection,'settings_revision':saved['revision'],
                'matched_stage':matched,'catalog_sha256':catalog['sha256'],
                'catalog_source':catalog['source'],
                'source':'cli_default' if selection['model'] is None else 'explicit_stage',
                'requested_default':selection['model'] is None,
                'actual_model_known':False}

    def resolve(self,role):
        return self._resolve(role,self._read(),self.catalog())

    def freeze_job_settings(self,role,surface=None):
        return self.resolve('research_chat' if surface=='research_chat' else role)

    def view(self):
        saved=self._read();catalog=self.catalog()
        return {**copy.deepcopy(saved),'catalog':catalog,
                'stage_options':[{'id':k,'label':v} for k,v in STAGES.items()],
                'effective_stages':{stage:self._resolve(stage,saved,catalog) for stage in STAGES},
                'cli_default':self.default_observation(),
                'scope':'New jobs only; existing job settings and historical execution records stay unchanged.'}

    def update(self,patch,expected_revision=None):
        if not isinstance(patch,dict) or set(patch)!={'stages'} or not isinstance(patch['stages'],dict):
            raise ValueError('Update requires a stages object')
        with self.lock.open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            saved=self._read()
            if expected_revision is not None and (type(expected_revision) is not int or expected_revision!=saved['revision']):
                raise Conflict('Model settings changed; reload before saving')
            updated=copy.deepcopy(saved);catalog=self.catalog()
            for stage,value in patch['stages'].items():
                if stage not in STAGES:raise ValueError('Unknown model stage')
                if value is None:
                    if stage=='default':updated['stages'][stage]=copy.deepcopy(DEFAULT)
                    else:updated['stages'].pop(stage,None)
                else:updated['stages'][stage]=validate_selection(value,catalog)
            updated.update(revision=saved['revision']+1,updated_at=time.time(),catalog_sha256_at_save=catalog['sha256'])
            atomic_json(self.path,updated)
        return self.view()
