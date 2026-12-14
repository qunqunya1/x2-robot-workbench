"""Run unchanged Panda v187 registration with the X2 camera's calibrated K.
Only projection is a sensor adapter; registration/refinement/selection unchanged.
This worker imports no simulator and accepts only saved observed point clouds.
"""
import sys,os
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];PANDA=ROOT.parent/'dual_arm_peg_in_hole';SOURCE=PANDA/'experiments/cross_embodiment_eval_20261025'
sys.path.insert(0,str(SOURCE))
import tabletop_registration_worker_v187 as worker
old_load=worker.load
def load(path):
    data=old_load(path)
    if 'camera_K' in data:
        K=data['camera_K']
        def project(points,camera,width,height):
            eye,R=camera;cv=(points-eye)@R;z=cv[:,2];u=K[0,0]*cv[:,0]/np.maximum(z,1e-9)+K[0,2];v=K[1,1]*cv[:,1]/np.maximum(z,1e-9)+K[1,2];valid=(z>0)&(u>=0)&(u<width)&(v>=0)&(v<height);return u,v,z,valid
        worker.visibility.project=project
    return data
worker.load=load
if __name__=='__main__':worker.main()
