"""Optional native candidate-worker deadline; preserve validation and metering."""
import functools
import inspect
import math
import os
from pathlib import Path
import time

from autobench.jobs import atomic_json


def validate_candidate_worker_timeout(value, stage_timeout):
    if value is None:
        return None
    if (type(stage_timeout) not in (int, float) or not math.isfinite(stage_timeout)
            or stage_timeout <= 0):
        raise ValueError('Finite positive stage timeout required')
    limit = min(stage_timeout, 7200)
    if (type(value) not in (int, float) or not math.isfinite(value)
            or not 0 < value <= limit):
        raise ValueError(f'Candidate worker timeout must be finite, positive and <= {limit} seconds')
    return float(value)


def _worker_fields(value, path='report'):
    """Copy reported identity/deadline fields without inventing child metadata."""
    found = {}
    if isinstance(value, dict):
        for key, item in value.items():
            name = str(key).lower()
            child = f'{path}.{key}'
            if any(token in name for token in ('worker', 'deadline', 'pid', 'process_identity')):
                found[child] = item
            found.update(_worker_fields(item, child))
    elif isinstance(value, (list, tuple)):
        for index, item in enumerate(value):
            found.update(_worker_fields(item, f'{path}[{index}]'))
    return found


def install_candidate_worker_policy(worker_module, runtime_module, workspace,
                                    budget_group, *, timeout_s=None,
                                    stage_timeout=3600, case_path=None,
                                    metered=False):
    timeout_s = validate_candidate_worker_timeout(timeout_s, stage_timeout)
    if timeout_s is None and not metered:
        return None  # Retain original objects and original SDK default deadline.
    if timeout_s is not None and case_path is None:
        raise ValueError('Explicit candidate worker timeout requires a case evidence directory')
    original = worker_module.validate_candidate_in_worker
    policy = (str(workspace), budget_group, timeout_s, stage_timeout,
              str(case_path), bool(metered))
    installed = getattr(original, '_autobench_worker_policy', None)
    if installed is not None:
        if installed != policy:
            raise ValueError('Candidate worker policy already installed with different parameters')
        return original
    alias = getattr(runtime_module, 'validate_candidate_in_worker', None)
    if alias is not None and alias is not original:
        raise RuntimeError('Native candidate worker runtime alias differs; refusing to replace unknown behavior')
    # Inspect binding identity only, never SDK implementation. Some releases
    # import the same callable under an underscore-prefixed runtime alias.
    runtime_aliases = [name for name, value in vars(runtime_module).items() if value is original]
    identity = {'module': original.__module__,
                'qualname': original.__qualname__,
                'public_signature': str(inspect.signature(original))}
    case = Path(case_path) if case_path is not None else None
    if timeout_s is not None:
        config = {'schema_version': 1, 'candidate_worker_timeout_s': timeout_s,
                  'stage_timeout_s': stage_timeout, 'maximum_timeout_s': min(stage_timeout, 7200),
                  'worker_callable': identity, 'runtime_aliases': runtime_aliases,
                  'adapter_pid': os.getpid(), 'configured_at_ns': time.time_ns(),
                  'scope': 'Infrastructure wall deadline only; original native validation, physics, sandbox and metering remain in force.'}
        atomic_json(case/'candidate_worker_policy.json', config)
        atomic_json(case/'candidate_worker_policy_history'/f"{config['configured_at_ns']}_{os.getpid()}.json", config)

    @functools.wraps(original)
    def guarded(staged, blueprint, **kwargs):
        call_kwargs = dict(kwargs)
        if timeout_s is not None:
            incoming = call_kwargs.get('deadline_s')
            call_kwargs['deadline_s'] = timeout_s if incoming is None else min(
                validate_candidate_worker_timeout(incoming, stage_timeout), timeout_s)
        receipt = None
        ledger = None
        moving = sum(j.get('type') != 'fixed' for j in blueprint.get('joints', []))
        if metered:
            from autobench.recovery_budget import RecoveryBudget
            ledger = RecoveryBudget(workspace)
            receipt = ledger.begin(budget_group, 'asset_checks', seconds=60*max(1, moving),
                context={'candidate': str(staged.root), 'native_function': 'validate_candidate_in_worker'})
        evidence = None
        evidence_path = None
        if timeout_s is not None:
            evidence = {'schema_version': 1, 'status': 'started',
                        'adapter_pid': os.getpid(), 'started_at_ns': time.time_ns(),
                        'candidate_root': str(staged.root), 'worker_callable': identity,
                        'configured_deadline_s': timeout_s,
                        'passed_public_deadline_s': call_kwargs['deadline_s'],
                        'stage_timeout_s': stage_timeout,
                        'metered': bool(metered), 'recovery_receipt': receipt,
                        'accepted_fcl_pose_count': len(call_kwargs['accepted_fcl_poses'])
                            if call_kwargs.get('accepted_fcl_poses') is not None else None}
            evidence_path = case/'candidate_worker_calls'/f"{evidence['started_at_ns']}_{os.getpid()}.json"
        seconds = None
        outcome = 'failed'
        try:
            if evidence_path is not None:
                atomic_json(evidence_path, evidence)
            result = original(staged, blueprint, **call_kwargs)
            report = result.report or {}
            if moving == 0 and report.get('joint_dynamics', {}).get('status') == 'no-applicable-checks':
                values = [v['simulated_seconds'] for v in report.get('free_root', {}).values()
                          if isinstance(v, dict) and 'simulated_seconds' in v]
                if values:
                    seconds = round(sum(values), 9)
            outcome = 'completed' if result.status == 'ok' else 'failed'
            if evidence is not None:
                envelope = getattr(result, 'envelope', None)
                fields = _worker_fields({'native_report': report, 'native_envelope': envelope}, '')
                reported_identity = any('pid' in key.lower() or 'process_identity' in key.lower() for key in fields)
                reported_deadline = any('deadline' in key.lower() for key in fields)
                evidence.update(status=outcome, native_result_status=result.status,
                                native_report=result.report, native_result_envelope=envelope,
                                native_report_worker_fields=fields,
                                worker_identity_reporting='copied_from_native_result' if reported_identity else 'not_reported_by_native_result',
                                worker_deadline_reporting='copied_from_native_result' if reported_deadline else 'not_reported_by_native_result')
            return result
        except BaseException as exc:
            if evidence is not None:
                evidence.update(status='raised', error_type=type(exc).__name__, error=str(exc))
            raise
        finally:
            # Exactly one settlement, including the native exception path.
            try:
                if ledger is not None:
                    ledger.settle(receipt, seconds=seconds, outcome=outcome)
            finally:
                if evidence_path is not None:
                    evidence.update(finished_at_ns=time.time_ns(), actual_simulated_seconds=seconds,
                                    metering_outcome=outcome)
                    atomic_json(evidence_path, evidence)

    guarded._autobench_worker_policy = policy
    worker_module.validate_candidate_in_worker = guarded
    for name in runtime_aliases:
        setattr(runtime_module, name, guarded)
    return guarded
