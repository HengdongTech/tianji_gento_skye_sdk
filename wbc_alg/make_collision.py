import itertools
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.spatial import ConvexHull
ROOT = str(Path(__file__).resolve().parents[1]) + '/' 
def verts(body):
    src=mj.MjModel.from_xml_path(ROOT+'Gento_Skye_v1_mj_sdk.urdf')
    g=[g for g in range(src.ngeom) if src.geom_bodyid[g]==src.body(body).id and src.geom_contype[g]][0]; k=src.geom_dataid[g]; a=src.mesh_vertadr[k]; V=src.mesh_vert[a:a+src.mesh_vertnum[k]].astype(float)
    R=np.zeros(9); mj.mju_quat2Mat(R,src.geom_quat[g]); return V@R.reshape(3,3).T+src.geom_pos[g]
def hull(V): return V[ConvexHull(V).vertices]
def box(lo,hi): return np.array(list(itertools.product(*zip(lo,hi))),float)
def old(name,org):
    # Dimensions measured from the old gripper model on main (Gento Skye urdf(gripper));
    # the finger box below covers every opening.
    return box([-.036,-.158,-.036],[.036,-.095,.082])
def parts():
    B=verts('base_link'); out=[('base_link','chassis',np.r_[B[B[:,2]<.44],box([-.33,-.274,.039],[.344,.275,.3])]),('base_link','column',B[(B[:,2]>.3)&(B[:,0]<-.15)&(B[:,2]<1.32)]),('base_link','mast',B[B[:,2]>1.29])]
    for b in ('waist_Link_1_prismatic','waist_Link_2','waist_Link_3','head_Link_1','head_Link_2'): out.append((b,b.replace('waist_Link_1_prismatic','carriage').replace('waist_Link_','torso').replace('_Link_',''),verts(b)))
    for s in 'LR':
        for i in range(8): b=(f'Link{i}_{s}' if i else f'Base_{s}'); out.append((b,f'{s}{i}',verts(b)))
        out+= [(f'Link7_{s}',f'{s}mount',old(f'Link8_{s}',[0,-.095,0])),(f'Link7_{s}',f'{s}grip',box([-.074,-.178,-.040],[.075,-.103,.044])),(f'Link7_{s}',f'{s}finger',box([-.072,-.264,-.019],[.072,-.169,.019]))]
    return [(b,n,hull(v)) for b,n,v in out]
def build(P,name='urdf'):
    spec=mj.MjSpec.from_file(ROOT+'wbc_alg/urdf/Gento_Skye_wbc.urdf')
    for b,n,v in P:
        spec.add_mesh(name=n,uservert=v.ravel().tolist()); g=spec.body(b).add_geom(); g.name=n; g.type=mj.mjtGeom.mjGEOM_MESH; g.meshname=n; g.density=0; g.contype=0; g.conaffinity=0
    return spec.compile()

HAND=('6','7','mount','grip','finger')
def pairs():
    P=[]
    body=['chassis','column','mast','carriage','torso2','torso3','head1','head2']
    for s in 'LR':
        for a in ('2','3','4','5','6','7','mount','grip','finger'):
            for b in body:
                if a=='2' and b in('torso3','head1','carriage','torso2'): continue
                P.append((s+a,b,'arm-body'))
        for a in ('7','mount','grip','finger'):
            for b in '1','2','3': P.append((s+a,s+b,'same arm'))
        for a in '56':
            for b in '12': P.append((s+a,s+b,'same arm'))
        for a in ('grip','finger','mount'): P.append((s+a,s+'4','same arm'))
    for a in ('2','3','4','5')+HAND:
        for b in ('2','3','4','5')+HAND: P.append(('L'+a,'R'+b,'hand-hand' if a in HAND and b in HAND else 'arm-arm'))
    for a in('torso3','head1','head2'):
        for b in('column','mast'): P.append((a,b,'torso-column'))
    return P

if __name__ == '__main__':
    P = parts()
    np.savez_compressed(Path(__file__).parent / 'urdf/collision_hulls.npz',
                        names=np.array([n for _, n, _ in P]),
                        bodies=np.array([b for b, _, _ in P]),
                        **{n: v.astype(np.float32) for _, n, v in P})
