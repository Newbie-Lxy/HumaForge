"""Collision-derived drum containment; includes both barrel and neck."""
import numpy as np
def _clip(poly,axis,value,sign):
    out=[]
    for a,b in zip(poly,np.roll(poly,-1,axis=0)):
        da=sign*(a[axis]-value);db=sign*(b[axis]-value)
        if da>=0:out.append(a)
        if (da<0)!=(db<0):out.append(a+(b-a)*(da/(da-db)))
    return np.asarray(out).reshape(-1,3)

def whole_drum_inside(points,faces,geometry):
    from soft_geometry import validate_mesh
    p,f=validate_mesh(points,faces);split=geometry['shoulder_split_m']
    for tri in p[f]:
        for sign,planes in [(-1,geometry['inner_cells'][0]),(1,geometry['inner_cells'][1])]:
            polygon=_clip(tri,1,split,sign)
            planes=np.asarray(planes)
            if len(polygon) and np.any(polygon@planes[:,:3].T+planes[:,3]<-1e-7):return False
    return True

