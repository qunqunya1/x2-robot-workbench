"""Read-only geometry guard for measured/swept arm configurations, no transport."""
from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco
import numpy as np


class LiveGraspGeometry:
    def __init__(self,folder,side,joint_names):
        folder=Path(folder);assets={}
        for mesh in ET.parse(folder/'encoder_configuration.urdf').getroot().findall('.//mesh'):
            path=Path(mesh.get('filename'));assets[path.name]=path.read_bytes()
        self.model=mujoco.MjModel.from_xml_string((folder/'scene.xml').read_text(encoding='utf8'),assets)
        self.data=mujoco.MjData(self.model);self.side=side;self.ids=[int(self.model.jnt_qposadr[self.model.joint(n).id]) for n in joint_names]
        self.model.geom_margin[:]=np.maximum(self.model.geom_margin,.012)
        self.joint_sides={self.model.joint(n).id:('left' if n.startswith('left_') else 'right') for n in joint_names}
        self.geom_side={}
        for g in range(self.model.ngeom):
            body=int(self.model.geom_bodyid[g]);arm=None
            while body:
                for j in range(int(self.model.body_jntadr[body]),int(self.model.body_jntadr[body]+self.model.body_jntnum[body])):
                    if j in self.joint_sides:arm=self.joint_sides[j]
                body=int(self.model.body_parentid[body])
            self.geom_side[g]=arm
        self.queries=0;self.last_q=None;self.minimum_gap=None

    def check(self,q):
        q=np.asarray(q,float)
        if q.shape!=(14,) or not np.isfinite(q).all():raise ValueError('Geometry requires14 measured finite joints')
        self.data.qpos[self.ids]=q;mujoco.mj_forward(self.model,self.data);self.queries+=1
        minimum=None
        for c in self.data.contact:
            g1,g2=int(c.geom1),int(c.geom2)
            if self.side not in (self.geom_side[g1],self.geom_side[g2]):continue
            table=any(self.model.geom(g).name=='real_observed_table' for g in (g1,g2))
            gap=float(c.dist);margin=.004
            minimum=gap if minimum is None else min(minimum,gap)
            if gap<margin:
                names=[self.model.body(int(self.model.geom_bodyid[g])).name for g in (g1,g2)]
                raise ValueError(f'Live geometry clearance {gap*1000:.2f}mm < {margin*1000:.1f}mm: {names}')
        self.minimum_gap=minimum

    def swept(self,a,b):
        a,b=np.asarray(a,float),np.asarray(b,float)
        count=max(1,int(np.ceil(np.max(np.abs(b-a))/.002)))
        for fraction in np.linspace(0,1,count+1):self.check(a+(b-a)*fraction)

    def measured(self,q):
        q=np.asarray(q,float)
        self.check(q)
        if self.last_q is not None:self.swept(self.last_q,q)
        self.last_q=q.copy()
