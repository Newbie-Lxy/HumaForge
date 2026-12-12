"""Replay frozen declarative score streams without starting any simulator."""
from pathlib import Path
import hashlib
import json
from autobench.jobs import atomic_json
from autobench.scoring import StrictMonitor


def audit_run(directory:Path,out:Path):
    directory=Path(directory);native=directory/'simulation'
    launch=json.loads((directory/'launch_manifest.json').read_text())
    run=json.loads((directory/'run_manifest.json').read_text())
    spec=json.loads((native/'frozen_spec.json').read_text());summary=json.loads((native/'summary.json').read_text())
    verified={}
    for source,relative in launch['source_snapshots'].items():
        actual=hashlib.sha256((directory/relative).read_bytes()).hexdigest()
        verified[source]=actual==launch['input_source_sha256'][source]
    episodes=[];resets=[]
    episode_count=len(summary.get('episodes',[])) or 2
    for i in range(episode_count):
        ep=native/f'episode_{i}';rows=[json.loads(x) for x in (ep/'control.jsonl').read_text().splitlines()]
        physics=[json.loads(x) for x in (ep/'physics.jsonl').read_text().splitlines()]
        reset=json.loads((ep/'reset_state.json').read_text());resets.append(reset)
        monitor=StrictMonitor(spec['score']['rule'],max_gap_s=1/spec['protocol']['control_hz']*1.01)
        matches=True
        handle_mode=spec['score'].get('implementation') in ('autobench.handle-transfer.v1','autobench.handle-transfer.v2')
        if handle_mode:
            from .handle_transfer import HandleMonitor
            h=HandleMonitor(spec['score']['handle_binding'],spec['protocol']['physics_dt'],spec['score']['implementation'])
            zero={'dt':spec['protocol']['physics_dt'],'contacts':[],'cup_state':reset['cup_state'],'finger_centers':[[100,100,100],[100,100,100]]}
            initial=h.update(0.,zero)
            matches &= initial['score']==rows[0]['score']
            for sample in physics:
                observed=h.update(sample['time_s'],sample['handle_sample']);matches &= observed==sample['handle_result']
            replay=observed['score']
            # Control output must be the corresponding actual last substep,
            # not a separately fabricated success stream.
            decimation=spec['protocol']['control_decimation']
            for row in rows[1:]:
                index=(row['step']+1)*decimation-1
                if index>=len(physics):matches=False;continue
                physical=physics[index]
                matches &= abs(physical['time_s']-row['time_s'])<1e-8
                matches &= physical['handle_result']['score']==row['score']
                matches &= physical['handle_result']['predicates']==row['predicates']
        for row in ([] if handle_mode else rows):
            replay=monitor.update(row['time_s'],row['predicates']);matches &= replay==row['score']
        step_rows=[x for x in rows if not x.get('reset')]
        complete=len(step_rows)==round(spec['task']['max_sim_s']*spec['protocol']['control_hz'])
        dense=len(physics)==len(step_rows)*spec['protocol']['control_decimation'] and all(x['sample']==j+1 for j,x in enumerate(physics))
        last=step_rows[-1]
        episodes.append({'episode':i,'score_replay_exact':matches,'score_status':replay['status'],'events':replay.get('events',{}),
            'observed_success':bool(replay['success'] and not rows[0]['score']['success'] and complete and dense and not any(x['fallen'] for x in step_rows)),
            'complete_horizon':complete,'dense_physics_samples':dense,'control_steps':len(step_rows),'physics_samples':len(physics),
            'initial_predicates':rows[0]['predicates'],'final_predicates':last['predicates'],'final_root_state':last['root_state'],
            'false_predicate_samples':{key:sum(not r['predicates'][key] for r in rows) for key in rows[0]['predicates']},
            'fallen':any(x['fallen'] for x in step_rows),'video_present':(ep/'overview.mp4').is_file(),
            'files_sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in ep.iterdir() if p.is_file()}})
    reset_equal=all(resets[0][k]==r[k] for r in resets[1:] for k in ('root_state','joint_q','history_frames','last_policy_action_max','cup_state') if k in resets[0])
    reported=summary.get('episodes',[])
    consistent=all(e['observed_success']==r['success'] for e,r in zip(episodes,reported))
    evidence_consistent=run.get('exit_code')==0 and consistent and summary.get('actual_seed',0)==summary.get('requested_seed',0) and all(verified.values()) and reset_equal and all(e['score_replay_exact'] and e['dense_physics_samples'] and e['complete_horizon'] for e in episodes)
    result={'kind':'offline_audit_of_actual_declarative_execution','run_directory':str(directory.resolve()),
        'positive_pass':summary['positive_pass'],'negative_control_pass':summary['negative_pass'],
        'acceptance_pass':bool(evidence_consistent and summary['positive_pass'] and summary['negative_pass']),
        'evidence_consistent':evidence_consistent,
        'source_snapshots_verified':all(verified.values()),'same_environment_reset_matches':reset_equal,'episodes':episodes,
        'scope':{'project_id':spec.get('project_id'),'instruction':spec['task']['instruction'],
                 'limit':'Only the frozen predicates and physical model of this run; no broader task claim'},
        'thresholds_unchanged':True,'additional_simulation_runs':0}
    atomic_json(out,result);return result
