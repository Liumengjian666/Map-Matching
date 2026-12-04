"""Double precision, piecewise DIRECT7 objective in the native Euler chart."""
import numpy as np
from scipy.spatial.transform import Rotation

OFFSETS = np.vstack((np.zeros((1,3), int), np.eye(3, dtype=int), -np.eye(3, dtype=int)))
G = np.array([[[0,0,0],[0,0,-1],[0,1,0]],
              [[0,0,1],[0,0,0],[-1,0,0]],
              [[0,-1,0],[1,0,0],[0,0,0]]], float)


def constants(resolution):
    c1, c2 = 4.5, .55/resolution**3
    a = np.log1p(c1/c2)
    return a, -2*np.log(np.log1p(c1*np.exp(-.5)/c2)/a)


def derivatives(x, points, order):
    angles = np.zeros((3,3))
    np.fill_diagonal(angles, x[3:])
    r = Rotation.from_rotvec(angles).as_matrix()
    q = points @ (r[0]@r[1]@r[2]).T + x[:3]
    if not order:
        return q, None, None
    deriv = G @ r
    partials = np.empty((3,3,3))
    for k in range(3):
        s = list(r)
        s[k] = deriv[k]
        partials[k] = s[0]@s[1]@s[2]
    j = np.empty((len(points),3,6))
    j[:,:,:3] = np.eye(3)
    j[:,:,3:] = np.einsum("na,kba->nbk", points, partials)
    if order==1:
        return q,j,None
    second = np.empty((3,3,3,3))
    for k in range(3):
        for l in range(k,3):
            s = list(r)
            if k==l:
                s[k] = G[k]@deriv[k]
            else:
                s[k],s[l] = deriv[k],deriv[l]
            second[k,l] = second[l,k] = s[0]@s[1]@s[2]
    k = np.einsum("na,klba->nbkl", points, second)
    return q,j,k


class Grid:
    def __init__(self, means, precision, resolution, keys=None):
        index = np.floor(means/resolution).astype(int) if keys is None else keys
        self.low = index.min(axis=0)
        self.shape = index.max(axis=0)-self.low+1
        self.size = resolution
        self.a,self.alpha = constants(resolution)
        self.lookup = np.full(tuple(self.shape), -1, np.int32)
        relative = index-self.low
        self.lookup[tuple(relative.T)] = np.arange(len(index))
        if np.count_nonzero(self.lookup>=0) != len(index):
            raise ValueError("exported voxel indices are not unique")
        self.means = np.vstack((means,np.zeros(3)))
        self.precision = np.concatenate((precision,np.zeros((1,3,3))))

    @classmethod
    def load(cls, path, resolution):
        table = np.loadtxt(path, ndmin=2)
        return cls(table[:,:3],table[:,3:12].reshape(-1,3,3),resolution)

    def match(self, world):
        index = np.floor(world/self.size).astype(int)[:,None,:]+OFFSETS-self.low
        valid = ((index>=0)&(index<self.shape)).all(axis=2)
        index[~valid] = 0
        return np.where(valid,self.lookup[tuple(index.transpose(2,0,1))],-1)

    def eval(self, x, points, order=2, cells=None):
        q,j,k = derivatives(x,points,order)
        if cells is None:
            cells = self.match(q)
        w = self.precision[cells]
        delta = q[:,None,:]-self.means[cells]
        v = np.einsum("nkij,nkj->nki",w,delta)
        expo = np.exp(-.5*self.alpha*np.einsum("nki,nki->nk",delta,v))
        # Match the native contribution gate where the branch is smooth.
        score = self.a*np.where((cells>=0)&(self.alpha*expo<=1),expo,0.)
        f = -score.sum(axis=1)
        if not order:
            return f,cells
        walpha = self.alpha*score
        vx = np.einsum("nk,nki->ni",walpha,v)
        g = np.einsum("ni,nij->nj",vx,j)
        if order==1:
            return f,g,cells
        ax = np.einsum("nk,nkij->nij",walpha,w)
        negative = np.einsum("nk,nki,nkj->nij",self.alpha*walpha,v,v,optimize=True)
        jt = j.transpose(0,2,1)
        a = jt@ax@j
        b = jt@(ax-negative)@j
        b[:,3:,3:] += np.einsum("ni,nijk->njk",vx,k)
        return f,g,b,a,cells
