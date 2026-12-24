import numpy as np,sys
sys.path.insert(0,'../../run/gmr')
from gmr import GMM
from scipy.stats import multivariate_normal as normal
w=np.array([.4,.6]);u=np.array([[0.,0.,0.],[.2,.3,.1]])
v=np.array([[[.08,.01,.02],[.01,.06,.01],[.02,.01,.05]],[[.06,.02,-.01],[.02,.07,.02],[-.01,.02,.04]]])
m=GMM(n_components=2,priors=w,means=u,covariances=v)
s=np.linspace(-4,4,8001)
for y in [np.array([.1,.2]),np.array([.3,-.2])]:
 c=m.condition([0,1],y)
 expected=sum(a*normal.pdf(np.column_stack((np.tile(y,(len(s),1)),s)),b,d) for a,b,d in zip(w,u,v))/sum(a*normal.pdf(y,b[:2],d[:2,:2]) for a,b,d in zip(w,u,v))
 actual=sum(a*normal.pdf(s,b,d) for a,b,d in zip(c.priors,c.means,c.covariances))
 err=max(abs(actual-expected));area=np.trapz(actual,s)
 print(y,err,area)
 assert err<1e-8 and abs(area-1)<1e-8
