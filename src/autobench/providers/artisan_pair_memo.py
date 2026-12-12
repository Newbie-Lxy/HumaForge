"""Reuse exact native FCL pair queries within one fixed request/world instance.

No poses, broad-phase candidates, thresholds or returned ContactRows are removed.
The key preserves exact backend transform/AABB bytes and object identity. The
cache is cleared whenever native request objects change and has a bounded size.
"""
from collections import OrderedDict
import functools
import struct


def install(sweep=None, *, maxsize=100000):
    if sweep is None:
        from sdk._core.v0.motion_engine import sweep
    original=sweep._narrow_probe
    if getattr(original,'_exact_native_pair_memo',False):return original
    cache=OrderedDict();requests=None;counts={'hits':0,'misses':0}
    @functools.wraps(original)
    def probe(left,right,margin,fcl,collision_request,distance_request):
        nonlocal requests
        current=(collision_request,distance_request)
        if requests is None or any(a is not b for a,b in zip(requests,current)):
            cache.clear();requests=current
        import numpy as np
        def identity(piece):
            obj=piece.collision_object
            return (id(obj),piece.resolved_piece_id,
                    obj.getRotation().tobytes(),obj.getTranslation().tobytes(),
                    np.asarray(piece.world_aabb,dtype=np.float64).tobytes())
        key=(identity(left),identity(right),struct.pack('>d',float(margin)))
        if key in cache:
            counts['hits']+=1;value=cache.pop(key);cache[key]=value;return value
        counts['misses']+=1
        value=original(left,right,margin,fcl,collision_request,distance_request)
        cache[key]=value
        if len(cache)>maxsize:cache.popitem(last=False)
        return value
    probe._exact_native_pair_memo=True
    probe.memo_counts=counts
    sweep._narrow_probe=probe
    return probe


def install_depth(depth=None, report=None, *, maxsize=4096):
    """Reuse full pair depth only for byte-identical selected collision objects.

    Pose application always occurs, including on a hit. DepthResult contains no
    pose id, so each native caller still emits its own original pose evidence.
    """
    if depth is None:
        from sdk._core.v0.motion_engine import depth,report
    original=depth.evaluate_depth
    if getattr(original,'_exact_native_depth_memo',False):return original
    cache=OrderedDict();current_world=None;counts={'hits':0,'misses':0}
    @functools.wraps(original)
    def evaluate(world,*,qpos,part_pair=None,element_pair=None,pose_is_set=False):
        nonlocal current_world
        if current_world is not world:cache.clear();current_world=world
        if not pose_is_set:world.set_pose(qpos)
        import numpy as np
        left,right=depth._selected_pieces(world,part_pair=part_pair,element_pair=element_pair)
        def identity(piece):
            obj=piece.collision_object
            return (id(obj),piece.resolved_piece_id,obj.getRotation().tobytes(),
                    obj.getTranslation().tobytes(),np.asarray(piece.world_aabb,dtype=np.float64).tobytes())
        key=(part_pair,element_pair,tuple(identity(p)for p in left+right))
        if key in cache:
            counts['hits']+=1;result=cache.pop(key);cache[key]=result;return result
        counts['misses']+=1
        result=original(world,qpos=qpos,part_pair=part_pair,element_pair=element_pair,pose_is_set=True)
        cache[key]=result
        if len(cache)>maxsize:cache.popitem(last=False)
        return result
    evaluate._exact_native_depth_memo=True;evaluate.memo_counts=counts
    depth.evaluate_depth=evaluate
    if report is not None:report.evaluate_depth=evaluate
    return evaluate
