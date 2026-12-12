"""Registered safe review boundaries; UI choices reflect executable boundaries.

New entries require a pipeline transition and evidence/acknowledgement contract,
not only a new label. Mid-process suspension is deliberately not advertised.
"""
CHECKPOINTS=(
 {'id':'blueprint','order':0,'label':'Artisan 设计蓝图完成后暂停','artifact':'AssetBlueprint','boundary':'native blueprint_gate verifies completed design and frozen file hash before coding'},
 {'id':'assets','order':1,'label':'物体资产准备后暂停','artifact':'AssetBundle','boundary':'all required generated/reused assets ready; scene has not started'},
 {'id':'scene','order':2,'label':'场景准备后暂停','artifact':'SceneInstance','boundary':'native scene export ready; import/remaining preparation awaits explicit resume'},
)
IDS=tuple(c['id'] for c in CHECKPOINTS)
ORDER={c['id']:c['order'] for c in CHECKPOINTS}
