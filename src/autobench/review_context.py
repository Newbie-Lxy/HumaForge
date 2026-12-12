"""Bound read-only visual-review context without rewriting project evidence."""
from .jobs import digest


def focus_visual_review(context):
    selected = (context.get('selected_artifact_inspection') or []) + [{'artifact_id':t['id']} for t in context.get('selected_targets',[]) if t['kind']=='artifact']
    if not selected and not context.get('selected_targets'):
        return context
    snapshot = context['snapshot']
    full_contents = context['artifact_contents']
    wanted = {item['artifact_id'] for item in selected}
    # Preserve the agreed requirements and executable design alongside the asset.
    semantic_types = {'IntentSpec', 'MeasurementSpec', 'ChangeRequest', 'TaskSpec',
                      'ScoreSpec', 'ProtocolSpec', 'RobotProfile', 'SceneSpec', 'BindingMap'}
    wanted |= {aid for aid, art in snapshot['artifacts'].items() if art['type'] in semantic_types}
    omitted = [aid for aid in full_contents if aid not in wanted]
    context['artifact_contents'] = {aid: body for aid, body in full_contents.items() if aid in wanted}
    context['snapshot'] = {key: snapshot[key] for key in ('id', 'revision', 'raw_input', 'locks') if key in snapshot}
    context['snapshot']['artifacts'] = {
        aid: {key: art[key] for key in ('id', 'type', 'version', 'content_hash', 'freshness') if key in art}
        for aid, art in snapshot['artifacts'].items()}
    context['review_context_scope'] = {
        'source_snapshot_sha256': digest(snapshot), 'omitted_artifact_bodies': omitted,
        'omitted_snapshot_fields': ['history', 'build_dag', 'evidence', 'artifact producer/input details'],
        'note': 'Read-only visual review. Omitted bodies are NOT inspected. Full original snapshot and receipts remain in ProjectStore. Do not claim their tests passed. Build/change execution uses a fresh complete snapshot.'}
    context['conversation'] = [m for m in context.get('conversation', []) if m['role'] != 'system']
    return context


def compact_business_context(context):
    """Keep exact identities and actionable specs, omit duplicate verbose receipts.

    Immutable jobs/store retain originals. Omission is explicit and details remain
    available through project.inspect; this does not rewrite stored evidence.
    """
    import copy
    context=copy.deepcopy(context)
    def body(value):
        if not isinstance(value,dict):return value
        value=dict(value)
        for key in ('native_acceptance','backend_conversion'):
            if key in value:
                report=value[key]
                value[key]={'full_report_sha256':digest(report),'scope':'Verbose native receipt omitted; stored in exact AssetBundle.',
                            **({k:report[k] for k in ('status','accepted','accepted_asset','candidate_id','pass','outcome') if k in report} if isinstance(report,dict) else {})}
        if value.get('run_directory'):
            keep=('run_directory','job_status','task_success','negative_control_pass','native_summary','independent_audit','project_id','project_revision','snapshot_hash','videos','exit_code')
            value={k:v for k,v in value.items() if k in keep}
        return value
    context['artifact_contents']={k:body(v) for k,v in context.get('artifact_contents',{}).items()}
    for t in context.get('selected_targets',[]):
        for key in ('content','asset_content'):
            if key in t:t[key]=body(t[key])
    for t in context.get('selected_artifact_inspection',[]):
        if 'artifact_content' in t:t['artifact_content']=body(t['artifact_content'])
    snap=context.get('snapshot')
    if snap:
        source_hash=digest(snap)
        context['snapshot']={k:v for k,v in snap.items() if k in ('id','revision','raw_input','locks','build_dag','evidence','artifacts')}
        context['snapshot']['artifacts']={aid:{k:v for k,v in a.items() if k!='producer'}|{'producer':{k:v for k,v in a.get('producer',{}).items() if k in ('kind','tool','name')}} for aid,a in snap['artifacts'].items()}
        context['context_omissions']={'source_snapshot_sha256':source_hash,'omitted':'Snapshot history, verbose producer traces and duplicate native receipt bodies; exact references retained. Read details on demand.'}
    if context.get('stage_confirmation'):
        context['stage_confirmation']['targets']=[{k:v for k,v in t.items() if k in ('kind','id','hash','version','scene_id','instance_id')} for t in context['stage_confirmation'].get('targets',[])]
    history=context.get('conversation',[])
    if len(history)>16:context['conversation']=history[:2]+history[-14:];context['conversation_omission']='Middle historical turns remain in project conversation; latest requirements and selected exact artifacts supplied.'
    return context
