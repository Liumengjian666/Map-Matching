"""Controlled resolution objective and directional measurement limits."""
import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from independent import write


def update(p,r,z,L=None):
    if L is None:
        L=np.eye(len(z))
    s=L@(p+r)@L.T
    gain=np.linalg.solve(s,L@p).T
    return gain@(L@z),p-gain@s@gain.T


def validate(out):
    coarse=np.array([100.,1.,80.])
    fine=np.array([110.,20.,75.])
    literal=[dict(control="BUDGET_ONE",method=name,choice="ABC"[i],coarse=coarse[i],fine=fine[i],
                  final_value=(max(coarse[i],fine[i]) if name=="ADAPTIVE" else fine[i]))
             for name,i in (("LOCAL_CURVATURE_PROXY",0),("INCREMENT",np.argmax(fine-coarse)),
                            ("ABSOLUTE",np.argmax(fine)),("ADAPTIVE",np.argmax(np.maximum(coarse,fine))))]
    assert literal[1]["choice"]=="B" and literal[2]["choice"]=="A"
    assert literal[3]["final_value"]==110.
    # Independent candidate noise increases enough to reverse resolution preference.
    dc,df=.12,.17
    unc_c,unc_f=.01,.07
    conservative_value=lambda d,b,s: max(0.,d*d-2*b*d)/(2*s*s)
    p0,p1=conservative_value(dc,.02,unc_c),conservative_value(df,.06,unc_f)
    assert p0>p1
    literal+= [dict(control="LARGER_DIFFERENCE_NOISIER",method="CONSERVATIVE",choice="COARSE",
                    coarse=p0,fine=p1,final_value=p0),
               dict(control="IDENTICAL_REPEATED_MODES",method="ANY",choice="AMBIGUOUS",coarse=0.,fine=0.,final_value=0.)]
    write(out/"NUMERICAL_OBJECTIVE_CONTROLS.csv",literal)
    rng=np.random.default_rng(4965)
    x=rng.normal(size=(7,7))
    p=x@x.T*.003+.002*np.eye(7)
    r=np.diag([.01]*3+[.001]*4)
    w=np.r_[.83,-.41,.378,0.,0.,0.,0.];w/=np.linalg.norm(w)
    basis=np.linalg.svd(w[None,:],full_matrices=True)[2][1:]
    weak_spike=1.90*w
    normal=np.array([.12,-.03,.05,.07,.002,0.,.003])
    noise=r+.99*np.outer(w,w)
    xfull,cfull=update(p,r,normal+weak_spike)
    down,cp=update(p,noise,normal+weak_spike)
    rejected,cq=update(p,r,normal+weak_spike,basis)
    invariant,_=update(p,r,normal,basis)
    assert np.allclose(rejected,invariant,atol=1e-12)
    assert np.linalg.norm(down-xfull)>.1
    assert np.allclose(update(p,r,normal+weak_spike+w, basis)[0],rejected,atol=1e-12)
    G=Rotation.from_euler("ZYX",[.45,.18,-.29]).as_matrix()
    A=np.eye(7);A[:3,:3]=G
    actual,_=update(A@p@A.T,A@r@A.T,A@(normal+weak_spike),basis@A.T)
    assert np.allclose(actual,A@rejected,atol=1e-12)
    good,_=update(p,r,.03*w)
    records=[dict(control="WEAK_ONLY_1P9M_CORRUPTION",arm=arm,weak_update_m=float(w@z),state_update_norm=np.linalg.norm(z),
                  min_noise_eig=np.linalg.eigvalsh(n)[0],posterior_min_eig=np.linalg.eigvalsh(c)[0])
             for arm,z,n,c in (("FULL",xfull,r,cfull),("DOWNWEIGHT",down,noise,cp),("DROP",rejected,r,cq))]
    records.append(dict(control="LEGAL_WEAK_RESTORED",arm="FULL_NEXT_SCAN",weak_update_m=float(w@good),
                         state_update_norm=np.linalg.norm(good),min_noise_eig=.001,posterior_min_eig=np.linalg.eigvalsh(cfull)[0]))
    write(out/"NUMERICAL_DIRECTION_CONTROLS.csv",records)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("out",type=Path)
    validate(p.parse_args().out)
