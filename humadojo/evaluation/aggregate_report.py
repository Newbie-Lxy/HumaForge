"""Aggregate completed episode judgments without hiding scoring failures.

The per-episode :class:`Judge` result remains authoritative.  This module only
summarizes a set of those immutable terminal records (normally the three
official seeds for one task, or a larger controller comparison).  Episodes
whose scorer raised an evidence error are reported separately and are excluded
from the success-rate denominator; a physically invalid policy episode remains
a scored failure.
"""
from collections import Counter, defaultdict
import json
from pathlib import Path


def _result(row):
    """Accept a terminal result, a judgment record, or an episode wrapper."""
    if not isinstance(row, dict):
        raise TypeError('episode record must be a dict')
    for key in ('result', 'last', 'evaluation_result'):
        value = row.get(key)
        if isinstance(value, dict) and ('success' in value or 'scoring_error' in value):
            return value
    return row


def _mean(values):
    return sum(values) / len(values) if values else None


def summarize_episode_records(records, *, task_id=None, metadata=None):
    rows = [_result(x) for x in records]
    scored = [r for r in rows if not r.get('scoring_error')]
    successes = [r for r in scored if bool(r.get('success'))]
    final = [float(r['final_progress']) for r in scored if r.get('final_progress') is not None]
    peak = [float(r['peak_progress']) for r in scored if r.get('peak_progress') is not None]
    phase_values = defaultdict(list)
    phase_pass = Counter()
    terminations = Counter(str(r.get('termination_reason') or 'unknown') for r in rows)
    invalid = Counter()
    for r in scored:
        bad = r.get('invalid')
        if bad:
            invalid[str(bad)] += 1
        for c in r.get('components') or []:
            name = str(c.get('name', 'unnamed'))
            fraction = float(c.get('fraction', 0.0))
            phase_values[name].append(fraction)
            if fraction >= 1.0 - 1e-9:
                phase_pass[name] += 1
    phases = {
        name: {
            'episode_count': len(values),
            'passed_count': phase_pass[name],
            'pass_rate': phase_pass[name] / len(values) if values else None,
            'mean_progress': _mean(values),
        }
        for name, values in sorted(phase_values.items())
    }
    per_episode = []
    for i, r in enumerate(rows):
        per_episode.append({
            'index': i,
            'task_id': r.get('task_id', task_id),
            'instance_id': r.get('instance_id'),
            'seed': r.get('seed'),
            'success': bool(r.get('success')) if not r.get('scoring_error') else None,
            'final_progress': r.get('final_progress'),
            'peak_progress': r.get('peak_progress'),
            'components': r.get('components', []),
            'events': r.get('events', {}),
            'invalid': r.get('invalid'),
            'scoring_error': r.get('scoring_error'),
            'termination_reason': r.get('termination_reason'),
        })
    out = {
        'schema_version': 'aggregate-v1',
        'task_id': task_id or next((r.get('task_id') for r in rows if r.get('task_id')), None),
        'episode_count': len(rows),
        'scored_episode_count': len(scored),
        'scoring_error_count': len(rows) - len(scored),
        'success_count': len(successes),
        'success_rate': len(successes) / len(scored) if scored else None,
        'mean_final_progress': _mean(final),
        'median_final_progress': sorted(final)[len(final) // 2] if final and len(final) % 2 else ((sorted(final)[len(final)//2-1] + sorted(final)[len(final)//2]) / 2 if final else None),
        'mean_peak_progress': _mean(peak),
        'phase_rates': phases,
        'termination_counts': dict(sorted(terminations.items())),
        'invalid_counts': dict(sorted(invalid.items())),
        'metadata': metadata or {},
        'per_episode': per_episode,
    }
    return out


def write_aggregate_report(path, records, *, task_id=None, metadata=None):
    report = summarize_episode_records(records, task_id=task_id, metadata=metadata)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    return report
