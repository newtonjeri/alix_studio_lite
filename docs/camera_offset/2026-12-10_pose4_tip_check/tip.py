"""Where is the commode's front tip (smallest base_link x of the lid/bowl top) in a pose-4 frame, and is it in view?"""
import json, sys, numpy as np
stem = sys.argv[1]
d = json.load(open(stem + '.json'))
dep = np.load(stem + '_depth.npy').astype(float)
if dep.max() > 50: dep /= 1000.0          # mm -> m
K = d['intrinsics']; T = np.array(d['camera_to_world'])
h, w = dep.shape
v, u = np.mgrid[0:h, 0:w]
z = dep; ok = z > 0.1
x = (u - K['cx']) / K['fx'] * z; y = (v - K['cy']) / K['fy'] * z
P = np.stack([x, y, z, np.ones_like(z)], -1)[ok] @ T.T
uu, vv = u[ok], v[ok]
top = (P[:, 2] > 0.30) & (P[:, 2] < 0.60) & (P[:, 0] > 0.3) & (P[:, 0] < 1.3) & (np.abs(P[:, 1]) < 0.4)
Q, qu, qv = P[top], uu[top], vv[top]
print(f"{stem[-45:]}: pole cam z {T[2,3]:.3f}  commode-top pts {len(Q)}")
for pct in (0.0, 0.1, 1.0):
    xt = np.percentile(Q[:, 0], pct)
    sel = Q[:, 0] <= xt + 0.002
    print(f"  x p{pct:<4} = {xt*1000:7.1f} mm   at y {np.median(Q[sel,1])*1000:6.1f} mm, z {np.median(Q[sel,2])*1000:5.1f}"
          f"   pixels u {qu[sel].min()}-{qu[sel].max()} v {qv[sel].min()}-{qv[sel].max()} (image {w}x{h})")
# is the extreme on the image border?
sel = Q[:, 0] <= np.percentile(Q[:, 0], 0.5)
edge = (qu[sel] < 5) | (qu[sel] > w - 6) | (qv[sel] < 5) | (qv[sel] > h - 6)
print(f"  share of the frontmost 0.5 % on the image border: {edge.mean()*100:.0f} %")
