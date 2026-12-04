"""Check fixed-correspondence bias, variance and regression counterexamples."""
import csv
import sys

import numpy as np
from scipy.linalg import eigh

rng = np.random.default_rng(514)
rows = []
for name, a, b, rho, w in (
    ("weak_unbiased", [.3]*8, [0.]*8, 0., np.ones(8)),
    ("higher_H_bias", [.8]*8, [.038]*8, 0., np.ones(8)),
    ("correlated_wall", [.8]*8, [.038]*8, .75, np.ones(8)),
    ("heterogeneous_weights", np.linspace(.2,.8,8), np.linspace(-.04,.02,8),.35,np.linspace(.1,1.,8)),
):
    a,b = np.array(a),np.array(b)
    sigma = .008
    R=sigma*sigma*((1-rho)*np.eye(len(a))+rho)
    aw=w*a
    H=aw@a
    bias=-(aw@b)/H
    variance=(aw@R@aw)/H**2
    epsilon=rng.multivariate_normal(np.zeros(len(a)),R,size=150000)
    error=-(epsilon+b)@aw/H
    bound=np.abs(aw)@np.abs(b)/H
    assert abs(error.mean()-bias)<4e-4 and abs(error.var()/variance-1)<.025
    assert abs(bias)<=bound+1e-14
    rows.append(dict(case=name,trials=len(error),H=H,bias_m=bias,observed_bias_m=error.mean(),
                     variance_m2=variance,observed_variance_m2=error.var(),mse_m2=variance+bias**2,
                     observed_mse_m2=np.mean(error**2),known_control_bias_bound_m=bound,rho=rho))
with open(sys.argv[1],"w",newline="") as f:
    writer=csv.DictWriter(f,fieldnames=rows[0],lineterminator="\n");writer.writeheader();writer.writerows(rows)

# Physical Schur weak eigendirection is equivariant under a change in map orientation.
P=rng.normal(size=(300,3))
N=rng.normal(size=(300,3))*[.1,1,1]
N/=np.linalg.norm(N,axis=1)[:,None]
def weak(p,n):
    J=np.c_[n,np.cross(p,n)/5.]
    H=J.T@J
    T=H[:3,:3]-H[:3,3:]@np.linalg.solve(H[3:,3:],H[3:,:3])
    v,U=eigh(T)
    return v[0]/sum(v),U[:,0]
q,_=np.linalg.qr(rng.normal(size=(3,3)))
if np.linalg.det(q)<0:q[:,0]*=-1
ratio,v=weak(P,N)
rotated,vr=weak(P@q.T,N@q.T)
assert abs(ratio-rotated)<1e-12 and abs(abs(vr@(q@v))-1)<1e-12
print("numeric MSE and rotated Schur checks pass",ratio,rotated,abs(vr@(q@v)))
