"""Process-local metering around the unmodified Artisan probe runner."""
import os,runpy
import mujoco
from autobench.providers.artisan_collision import install as collision_stage
collision_stage()
from autobench.recovery_budget import RecoveryBudget
ledger=RecoveryBudget(os.environ['AUTOBENCH_PROBE_WORKSPACE']);group=os.environ['AUTOBENCH_PROBE_GROUP']
token=None;seconds=0.;outcome='failed'
original_forward=mujoco.mj_forward;original_step=mujoco.mj_step

def begin():
    global token
    if token is None:
        token=ledger.begin(group,'asset_checks',seconds=10,context={'tool':'Artisan native probe_model','physical_time_meter':'MuJoCo mj_step; mj_forward integrates zero seconds'})

def forward(*a,**kw):
    begin();return original_forward(*a,**kw)

def step(model,data,*a,**kw):
    global seconds
    begin();dt=float(model.opt.timestep)*int(kw.get('nstep',a[0] if a else 1))
    result=original_step(model,data,*a,**kw);seconds+=dt
    return result

mujoco.mj_forward=forward;mujoco.mj_step=step
try:
    try:runpy.run_module('pipeline.tools.probe_model.runner',run_name='__main__')
    except SystemExit as exc:
        if exc.code not in (None,0):raise
    outcome='completed'
finally:
    ledger.settle(token,seconds=round(seconds,9),outcome=outcome)
