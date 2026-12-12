"""Non-streaming official Responses / Messages, and explicit compatible protocols.
No subscription credentials. Transport is disabled unless explicitly configured.
"""
from __future__ import annotations
import base64, copy, json, os, time, math, re, hashlib, urllib.request, urllib.error
from pathlib import Path
from jsonschema import validate
from autobench.jobs import canonical

class ProviderError(RuntimeError): pass
class UnsupportedCapability(ProviderError): pass

def strict_schema(schema):
    if not isinstance(schema,dict):return False
    if schema.get('type')=='object':
        props=schema.get('properties',{})
        return schema.get('additionalProperties') is False and set(schema.get('required',[]))==set(props) and all(strict_schema(v) for v in props.values())
    if schema.get('type')=='array':return strict_schema(schema.get('items',{}))
    return schema.get('type') in {'string','number','integer','boolean','null'} or 'enum' in schema

def wire_tool_name(name):
    return name if re.fullmatch(r'[A-Za-z0-9_-]{1,64}',name) else 'tool_'+hashlib.sha256(name.encode()).hexdigest()[:32]

class APIClient:
    def __init__(self, config, transport=None, budget_store=None):
        self.config=copy.deepcopy(config); self.transport=transport or self._http
        self.offline=transport is not None
        self.protocol=config['protocol']
        if self.protocol not in {'responses','anthropic_messages','chat_completions'}: raise UnsupportedCapability(self.protocol)
        if not config.get('model'): raise ValueError('Explicit account-resolved model ID required')
        if config.get('stream'): raise UnsupportedCapability('Only non-streaming transport is implemented')
        self.history=[]
        self.reserved_usd=0.0
        self.budget_store=budget_store

    def _http(self,url,headers,body):
        req=urllib.request.Request(url,data=canonical(body).encode(),headers=headers,method='POST')
        # Never forward authorization to redirected hosts.
        class NoRedirect(urllib.request.HTTPRedirectHandler):
            def redirect_request(self,*args,**kwargs): return None
        try:
            with urllib.request.build_opener(NoRedirect).open(req,timeout=self.config.get('timeout_s',120)) as response:
                return json.load(response)
        except urllib.error.HTTPError as exc:
            raise ProviderError(f'HTTP {exc.code}; provider response withheld to protect secrets') from None
        except (TimeoutError,urllib.error.URLError) as exc:
            raise ProviderError(f'Transport {type(exc).__name__}; delivery unknown; do not retry automatically') from None

    def _image(self,media):
        if 'data_url' in media: return media['data_url']
        path=Path(media['path']);mime=media.get('mime_type','image/png')
        if mime not in {'image/png','image/jpeg','image/webp','image/gif'}: raise UnsupportedCapability(mime)
        data=path.read_bytes()
        if media.get('sha256') and hashlib.sha256(data).hexdigest()!=media['sha256']:
            raise ProviderError('Frozen media identity mismatch')
        return f'data:{mime};base64,'+base64.b64encode(data).decode()

    def build(self,job,tool_results=None,previous=None):
        c=self.config;p=self.protocol
        job=copy.deepcopy(job)
        if not job.get('media'):
            context=job.get('context',{})
            job['media']=context.get('attachments',{}).get('media',[]) or [
                {'path':m['frozen_path'],**({'sha256':m['sha256']} if m.get('sha256') else {})} for m in context.get('media_manifest',[])]
        inline=[]
        def detach_images(value):
            if isinstance(value,dict):
                if value.get('type') in {'input_image','image_url'} and 'image_url' in value:
                    url=value['image_url']
                    if isinstance(url,dict):url=url.get('url')
                    if not isinstance(url,str) or not url.startswith('data:image/'):raise UnsupportedCapability('Native image must be a frozen data URL')
                    inline.append({'data_url':url})
                    return {'type':'image_reference','attachment_index':len(inline)-1}
                return {k:detach_images(v) for k,v in value.items()}
            if isinstance(value,list):return [detach_images(v) for v in value]
            return value
        job['context']=detach_images(job.get('context',{}))
        if inline:job['media'].extend(inline)
        text=canonical({'role':job['role'],'objective':job['objective'],'context':job.get('context',{}),'constraints':job.get('constraints',[])})
        tools=job.get('allowed_tools',[])
        schema=job.get('output_schema')
        wrapped=bool(schema) and not strict_schema(schema)
        if wrapped:
            text += '\nOutput contract: return decision_json as a JSON-encoded string satisfying this original schema: '+canonical(schema)
            schema={'type':'object','properties':{'decision_json':{'type':'string'}},'required':['decision_json'],'additionalProperties':False}
        if c.get('supports_images') is False and job.get('media'): raise UnsupportedCapability('images')
        if c.get('supports_tools') is False and tools: raise UnsupportedCapability('tools')
        if c.get('supports_structured') is False and schema: raise UnsupportedCapability('structured outputs')
        if p=='responses':
            content=[{'type':'input_text','text':text}]+[{'type':'input_image','image_url':self._image(m)} for m in job.get('media',[])]
            body={'model':c['model'],'input':[{'role':'user','content':content}],'store':False,'stream':False,'max_output_tokens':c.get('max_output_tokens',4096)}
            if schema: body['text']={'format':{'type':'json_schema','name':'decision','schema':schema,'strict':True}}
            if tools: body['tools']=[{'type':'function','name':wire_tool_name(t['name']),'description':t.get('description',''),'parameters':t['parameters'],'strict':strict_schema(t['parameters'])} for t in tools]
            if c.get('reasoning'): body['reasoning']=c['reasoning']
            if previous:
                body['input']=previous['request']['input']+previous['raw']['output']+[
                    {'type':'function_call_output','call_id':t['id'],'output':canonical(t['output'])} for t in tool_results or []]
            endpoint=c.get('endpoint','https://api.openai.com/v1/responses')
        elif p=='anthropic_messages':
            content=[{'type':'text','text':text}]
            for media in job.get('media',[]):
                header,data=self._image(media).split(',',1)
                content.append({'type':'image','source':{'type':'base64','media_type':header[5:].split(';')[0],'data':data}})
            body={'model':c['model'],'max_tokens':c.get('max_output_tokens',4096),'messages':[{'role':'user','content':content}],'stream':False}
            if schema:body['output_config']={'format':{'type':'json_schema','schema':schema}}
            if tools:body['tools']=[{'name':wire_tool_name(t['name']),'description':t.get('description',''),'input_schema':t['parameters']} for t in tools]
            if c.get('thinking'):body['thinking']=c['thinking']
            if c.get('output_effort'):body.setdefault('output_config',{})['effort']=c['output_effort']
            if c.get('reasoning'): raise UnsupportedCapability('OpenAI reasoning parameters are not Anthropic thinking')
            if previous:
                body['messages']=previous['request']['messages']+[{'role':'assistant','content':previous['raw']['content']},
                    {'role':'user','content':[{'type':'tool_result','tool_use_id':t['id'],'content':canonical(t['output'])} for t in tool_results or []]}]
            endpoint=c.get('endpoint','https://api.anthropic.com/v1/messages')
        else:
            content=[{'type':'text','text':text}]+[{'type':'image_url','image_url':{'url':self._image(m)}} for m in job.get('media',[])]
            body={'model':c['model'],'messages':[{'role':'user','content':content}],'stream':False,'max_tokens':c.get('max_output_tokens',4096)}
            if schema:body['response_format']={'type':'json_schema','json_schema':{'name':'decision','strict':True,'schema':schema}}
            if tools:body['tools']=[{'type':'function','function':{'name':wire_tool_name(t['name']),'description':t.get('description',''),'parameters':t['parameters']}} for t in tools]
            if c.get('reasoning') or c.get('thinking'):raise UnsupportedCapability('Compatible provider requires explicitly supported parameters; no universal reasoning translation')
            if previous:
                body['messages']=previous['request']['messages']+[previous['raw']['choices'][0]['message']]+[
                    {'role':'tool','tool_call_id':t['id'],'content':canonical(t['output'])} for t in tool_results or []]
            endpoint=c.get('endpoint')
            if not endpoint:raise ValueError('Compatible endpoint required')
        return endpoint,body

    def call(self,job,tool_results=None,previous=None):
        if not self.offline and not self.config.get('paid_api_enabled'):
            raise PermissionError('Paid API route disabled')
        url,body=self.build(job,tool_results,previous)
        if not self.offline:
            # Conservative byte upper bound, including image budget supplied by operator.
            # Reservation is charged even for an ambiguous transport failure.
            rates=self.config.get('price_usd_per_million_tokens')
            if not rates or not all(k in rates for k in ('input','output')):
                raise ProviderError('Explicit verified provider input/output prices required for bounded live spend')
            if not all(isinstance(v,(int,float)) and math.isfinite(v) and v>=0 for v in rates.values()):
                raise ProviderError('Prices must be finite nonnegative numbers')
            if not self.budget_store:raise ProviderError('Live API requires durable JobStore budget ledger')
            input_bound=len(canonical(body).encode())+self.config.get('image_token_reservation',0)
            has_media=('data:image/' in canonical(body)) or bool(job.get('media') or job.get('context',{}).get('media_manifest') or job.get('context',{}).get('attachments',{}).get('media'))
            if has_media and self.config.get('image_token_reservation',0)<=0:
                raise ProviderError('Images require an explicit conservative token reservation')
            bound=(input_bound*rates['input']+self.config.get('max_output_tokens',4096)*rates['output'])/1e6
            self.budget_store.charge(job.get('budget_group',job['project_id']),'paid_api_usd',bound)
            self.reserved_usd+=bound
        headers={'Content-Type':'application/json'}
        if not self.offline:
            key=os.environ.get(self.config.get('api_key_env','ANTHROPIC_API_KEY' if self.protocol=='anthropic_messages' else 'OPENAI_API_KEY'))
            if not key:raise ProviderError('Configured API key environment variable is absent')
            if self.protocol=='anthropic_messages':headers.update({'x-api-key':key,'anthropic-version':'2023-06-01'})
            else:headers['Authorization']='Bearer '+key
        start=time.monotonic();raw=self.transport(url,headers,body);elapsed=time.monotonic()-start
        calls=[];chunks=[]
        if self.protocol=='responses':
            if raw.get('status') not in {None,'completed'}:raise ProviderError('Incomplete/failed response: '+str(raw.get('status')))
            for item in raw.get('output',[]):
                if item['type']=='function_call':calls.append({'id':item['call_id'],'name':item['name'],'arguments':json.loads(item['arguments'])})
                for part in item.get('content',[]):
                    if part['type']=='refusal':raise ProviderError('Provider refused request')
                    if part['type']=='output_text':chunks.append(part['text'])
        elif self.protocol=='anthropic_messages':
            if raw.get('stop_reason') in {'max_tokens','refusal','pause_turn'}:raise ProviderError('Incomplete/refused message: '+raw['stop_reason'])
            for item in raw.get('content',[]):
                if item['type']=='tool_use':calls.append({'id':item['id'],'name':item['name'],'arguments':item['input']})
                elif item['type']=='text':chunks.append(item['text'])
        else:
            choice=raw['choices'][0]
            if choice.get('finish_reason') in {'length','content_filter'}:raise ProviderError('Incomplete/filtered completion')
            message=choice['message'];chunks=[message.get('content') or '']
            calls=[{'id':t['id'],'name':t['function']['name'],'arguments':json.loads(t['function']['arguments'])} for t in message.get('tool_calls',[])]
        allowed={t['name']:t['parameters'] for t in job.get('allowed_tools',[])}
        wire_names={wire_tool_name(name):name for name in allowed}
        for call in calls:
            call['name']=wire_names.get(call['name'],call['name'])
            if call['name'] not in allowed:raise ProviderError('Unregistered model tool request')
            validate(call['arguments'],allowed[call['name']])
        output=None
        if not calls:
            try:output=json.loads(''.join(chunks)) if job.get('output_schema') else ''.join(chunks)
            except ValueError as exc:raise ProviderError('Invalid structured output') from exc
            if job.get('output_schema') and not strict_schema(job['output_schema']):
                try:output=json.loads(output['decision_json'])
                except (KeyError,ValueError,TypeError) as exc:raise ProviderError('Invalid structured decision envelope') from exc
            if job.get('output_schema'):validate(output,job['output_schema'])
        response={'job_id':job['job_id'],'input_digest':job['input_digest'],'status':'request_tools' if calls else 'completed',
            'output':output,'tool_requests':calls,'execution':{'driver':'api','protocol':self.protocol,'model_requested':self.config['model'],
              'model_returned':raw.get('model'),'usage':raw.get('usage'),'elapsed_s':elapsed,'cost_usd':None,'offline_contract':self.offline},'raw':raw,'request':body}
        response['execution']['reserved_cost_usd']=self.reserved_usd
        response['execution']['transport_retries']=0
        self.history.append(response);return response

    def run(self,job,execute_tool,max_rounds=4):
        previous=None;results=None;seen={}
        for _ in range(max_rounds):
            response=self.call(job,results,previous)
            if response['status']=='completed':return response
            results=[]
            for request in response['tool_requests']:
                identity=canonical([request['name'],request['arguments']])
                if request['id'] in seen:
                    if seen[request['id']][0]!=identity:raise ProviderError('Tool ID reused with different arguments')
                    output=seen[request['id']][1]
                else:
                    output=execute_tool(request);seen[request['id']]=(identity,output)
                results.append({'id':request['id'],'output':output})
            previous=response
        raise ProviderError('Finite model/tool round budget exhausted')
