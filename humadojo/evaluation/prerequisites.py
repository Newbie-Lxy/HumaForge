"""Fail closed for known environment defects, before any policy request.
These are invalid tasks / infrastructure gaps, not failed robot attempts.
"""
import json
from pathlib import Path
from episodes import file_sha
class TaskPrerequisiteError(RuntimeError):pass

def inspect(task,assets):
 assets=Path(assets);issues=[];evidence=[]
 if task=='U01':
  laws=json.loads((assets/'suitcase_laws.json').read_text());report=json.loads((assets/'suitcase_report.json').read_text())
  evidence=[{'path':str(assets/n),'sha256':file_sha(assets/n)}for n in ['suitcase.usda','suitcase_laws.json','suitcase_report.json']]
  bodies=set(report['body_records'])
  if not {'handle_extension','right_axle','left_axle'}.issubset(laws) or not {'case_body','pull_handle','right_wheel','left_wheel'}.issubset(bodies):
   issues.append('The E05 handle and both rolling axle bindings are required.')
  if evidence[0]['sha256'] != '1863e2b119cddafcbcb9684ab66ceeef3a00a01d691306abcb4155f48b190da2':
   issues.append('Changed E05 geometry requires checking handle travel and wheel radius.')
 if task=='U04':
  # The runtime now has an explicit native measurement binding.  Physical
  # admission still depends on the scene factory supplying that callback and
  # matching reset/contact receipts; do not turn asset presence into a pass.
  evidence.append({'path':'native_soft_quality_20261020/g1_contact_acceptance.json',
                   'scope':'fixed-base native G1 hanging-edge contact positive/negative fixture; not full garment transport'})
 return dict(task_id=task,status='invalid-task'if issues else'prerequisites-not-known-invalid',issues=issues,evidence=evidence,formal_admitted=False)

def require(task,assets):
 result=inspect(task,assets)
 if result['issues']:raise TaskPrerequisiteError('; '.join(result['issues']))
 return result
