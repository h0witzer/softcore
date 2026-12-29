"""One cage for any filled shape. The method sees only voxels: no features, no names, no kind.
Reference: a fine solve of the same voxels. Load: one end held, the other moved without turning."""
import numpy as np, scipy.sparse as sp, scipy.sparse.linalg as sl, sys, time
from scipy.ndimage import label
T0 = time.time(); E, NU = 1.0, 0.3 if sys.argv[1] == 'coil' else 0.45
C = np.array([(i, j, k) for i in (0, 1) for j in (0, 1) for k in (0, 1)])
def hexK(h):
    lam, mu = E*NU/((1+NU)*(1-2*NU)), E/(2*(1+NU)); D = np.zeros((6, 6)); D[:3, :3] = lam; D[range(3), range(3)] += 2*mu; D[3:, 3:] = np.eye(3)*mu
    K = np.zeros((24, 24)); g = 0.5/np.sqrt(3)
    for p in C*2*g+0.5-g:
        w = np.where(C, p, 1-p); B = np.zeros((6, 24))
        for a in range(8):
            d = [(1 if C[a, i] else -1)*np.prod([w[a, j] for j in range(3) if j != i])/h for i in range(3)]
            B[0, 3*a] = d[0]; B[1, 3*a+1] = d[1]; B[2, 3*a+2] = d[2]
            B[3, 3*a] = d[1]; B[3, 3*a+1] = d[0]; B[4, 3*a+1] = d[2]; B[4, 3*a+2] = d[1]; B[5, 3*a] = d[2]; B[5, 3*a+2] = d[0]
        # softer volume term so a nearly incompressible rubber does not lock the elements
        K += B.T@D@B*h**3/8
    return K
def shape(name):
    if name == 'bar': e, r, L = 0.5, 3.0, 40.0; box = (r+.5, L); f = lambda x, y, z: x*x+y*y < r*r
    if name == 'boot':
        e, L = 0.5, 18.0; box = (15.5, L); mid = lambda z: 11.5+3.0*np.cos(2*np.pi*z/6.0)
        f = lambda x, y, z: np.abs(np.hypot(x, y)-mid(z)) < 1.0*np.sqrt(1+(np.pi*np.sin(2*np.pi*z/6.0))**2)
    if name == 'coil':
        e, d, D, n, p = 0.3333333, 2.0, 11.0, 5, 4.0; L = n*p; box = (D/2+d/2+.4, L+d)
        def f(x, y, z):
            a = np.arctan2(y, x)/(2*np.pi); q = np.hypot(x, y)-D/2; z = z-d/2; ok = np.zeros(x.shape, bool)
            c = p/np.hypot(p, np.pi*D)
            for t in range(-1, n+1):
                s = a+t; dz = (z-p*np.clip(s, 0, n))/1.0; over = np.where(s < 0, -s, np.where(s > n, s-n, 0))*np.pi*D
                ok |= q*q+(dz*np.sqrt(1-c*c))**2+over**2 < d*d/4
            return ok
    R, H = box; m = int(np.ceil(R/e)); k = int(round(H/e)); ax = (np.arange(-m, m)+.5)*e; az = (np.arange(k)+.5)*e
    return e, f(*np.meshgrid(ax, ax, az, indexing='ij'))
def solve(K, A, g):
    """Least energy with A u = g, by a stiff tie."""
    s = 1e5*K.diagonal().max(); M = (K+s*(A.T@A)).tocsc(); u = sl.splu(M+sp.eye(M.shape[0])*1e-12*s, permc_spec='MMD_AT_PLUS_A').solve(s*(A.T@g)); return u@(K@u)
name = sys.argv[1]; e, occ = shape(name); lab, nl = label(occ); occ = lab == (np.argmax(np.bincount(lab[lab > 0])[1:])+1)
v = np.argwhere(occ); S = np.array(occ.shape)+1; nid = lambda q: q@np.array([S[1]*S[2], S[2], 1])
corner = v[:, None, :]+C[None]; un, inv = np.unique(nid(corner).ravel(), return_inverse=True); conn = inv.reshape(-1, 8); N = len(un)
pos = np.zeros((N, 3), int); pos[conn.ravel()] = corner.reshape(-1, 3)
dof = (conn[:, :, None]*3+np.arange(3)).reshape(-1, 24); Ke = hexK(e)
K = sp.coo_matrix((np.tile(Ke.ravel(), len(v)), (np.repeat(dof, 24, 1).ravel(), np.tile(dof, (1, 24)).ravel())), (3*N, 3*N)).tocsr()
zt = pos[:, 2].max(); pad = max(1, int(round(1.0/e))); lo, hi = np.flatnonzero(pos[:, 2] <= pad), np.flatnonzero(pos[:, 2] >= zt-pad); held = np.r_[lo, hi]
hd = (held[:, None]*3+np.arange(3)).ravel(); A = sp.csr_matrix((np.ones(len(hd)), (np.arange(len(hd)), hd)), (len(hd), 3*N))
def load(d): g = np.zeros((len(held), 3)); g[len(lo):, d] = 1; return g.ravel()
out = []
for h in [float(x) for x in sys.argv[2:]]:
    n = int(round(h/e)); cell = v//n; loc = v-cell*n
    for split in (False, True):
        cs, ci = np.unique(cell, axis=0, return_inverse=True); ci = ci.ravel(); piece = np.zeros(len(v), int); cnt = 0; owner = []
        order = np.argsort(ci, kind='stable'); cuts = np.searchsorted(ci[order], np.arange(len(cs)+1))
        for c in range(len(cs)):
            ix = order[cuts[c]:cuts[c+1]]
            if split:
                g = np.zeros((n,)*3, bool); g[tuple(loc[ix].T)] = True; l, k = label(g); piece[ix] = cnt+l[tuple(loc[ix].T)]-1
            else: k = 1; piece[ix] = cnt
            owner += [c]*k; cnt += k
        # corners are shared only where the material itself runs on into the next cell
        par = np.arange(cnt*8)
        def find(a):
            while par[a] != a: par[a] = par[par[a]]; a = par[a]
            return a
        idx = -np.ones(np.array(occ.shape)+1, int); idx[tuple(v.T)] = piece
        for d in range(3):
            nb = v.copy(); nb[:, d] += 1; q = idx[tuple(nb.T)]; b = (q >= 0) & (loc[:, d] == n-1)
            if split: pairs = np.unique(np.c_[piece[b], q[b]], axis=0)
            else:
                key = {tuple(c): i for i, c in enumerate(cs)}; pairs = [(i, key[t]) for i, c in enumerate(cs) if (t := tuple(c+np.eye(3, dtype=int)[d])) in key]
            for a, b2 in pairs:
                for k in range(8):
                    if C[k, d] == 1: k2 = k-(4, 2, 1)[d]; ra, rb = find(a*8+k), find(b2*8+k2); par[ra] = rb
        root = np.array([find(a) for a in range(cnt*8)]); _, cn = np.unique(root, return_inverse=True); Nc = cn.max()+1
        # each fine node rides on the corners of its piece
        first = np.zeros(N, int); first[conn.ravel()] = np.repeat(np.arange(len(v)), 8); w = (pos-cell[first]*n)/n
        W = np.prod(np.where(C[None], w[:, None], 1-w[:, None]), axis=2); cols = cn.reshape(-1, 8)[piece[first]]
        P = sp.csr_matrix((np.repeat(W.ravel(), 3), ((np.repeat(np.arange(N), 8)[:, None]*3+np.arange(3)).ravel(), (cols.ravel()[:, None]*3+np.arange(3)).ravel())), (3*N, 3*Nc))
        Kc = (P.T@K@P).tocsr(); out.append((h, split, cnt, Nc, P, [solve(Kc, A@P, load(d)) for d in (2, 0)]))
        print(f'   cage {h} {"apart" if split else "glued"} done {time.time()-T0:.0f} s', flush=True)
# the fine reference: conjugate gradients, with the finest split cage as its coarse level
free = np.setdiff1d(np.arange(3*N), hd); Kf = K[free][:, free].tocsr(); P = [o for o in out if o[1]][0][4][free]; P = P[:, np.flatnonzero(np.abs(P).sum(0).A1 if hasattr(np.abs(P).sum(0), 'A1') else np.asarray(np.abs(P).sum(0)).ravel())]
G = (P.T@Kf@P).tocsc(); lu = sl.splu(G+sp.eye(G.shape[0])*1e-9*G.diagonal().max()); Di = 1/Kf.diagonal()
M = sl.LinearOperator(Kf.shape, lambda r: Di*r.ravel()*0.6+P@lu.solve(P.T@r.ravel())); ref = []
for d in (2, 0):
    its = [0]; u = np.zeros(3*N); u[hd] = load(d); b = -(K[free][:, hd]@u[hd]); x, bad = sl.cg(Kf, b, tol=1e-5, maxiter=6000, M=M, callback=lambda _: its.__setitem__(0, its[0]+1)); u[free] = x; ref.append(u@(K@u))
    print(f'   fine solve {its[0]} rounds, {"NOT CONVERGED" if bad else "converged"}, {time.time()-T0:.0f} s', flush=True)
print(f'{name}: {len(v)} voxels; stretch {ref[0]:.4g}, sideways {ref[1]:.4g}')
if name == 'coil': print(f'   spring formula stretch {(E/2/(1+NU))*2**4/(8*11**3*5):.4g}')
if name == 'bar': print(f'   paper stretch {np.pi*9/38:.4g}, sideways {12*np.pi*81/4/38**3:.4g}')
for h, split, cnt, Nc, P, k in out:
    r = [k[0]/ref[0], k[1]/ref[1]]
    print(f'   cells {h:.1f} mm, walls {"apart" if split else "glued"}: {cnt:5d} cells {Nc:5d} nodes; too stiff by stretch x{r[0]:.2f}, sideways x{r[1]:.2f}; sideways after one correction x{r[1]/r[0]:.2f}')
