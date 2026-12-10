"""The lid's front outline in base_link: for each 10 mm band of y, the nearest x of the lid top. An apex in view has x
rising on both sides of its minimum; a cut-off one has its minimum at the end of the visible y range."""
import json, sys, numpy as np
stem = sys.argv[1]
d = json.load(open(stem + '.json')); dep = np.load(stem + '_depth.npy').astype(float)
if dep.max() > 50: dep /= 1000.0
K = d['intrinsics']; T = np.array(d['camera_to_world'])
h, w = dep.shape; v, u = np.mgrid[0:h, 0:w]; z = dep; ok = z > 0.1
P = np.stack([(u-K['cx'])/K['fx']*z, (v-K['cy'])/K['fy']*z, z, np.ones_like(z)], -1)[ok] @ T.T
lz = float(sys.argv[2]) if len(sys.argv) > 2 else 0.44
top = (np.abs(P[:, 2] - lz) < 0.02) & (P[:, 0] > 0.3) & (P[:, 0] < 1.3) & (np.abs(P[:, 1]) < 0.4)
Q = P[top]
print(stem[-40:], f"lid band z {lz:.3f}+-0.02, y range seen {Q[:,1].min()*1000:.0f}..{Q[:,1].max()*1000:.0f} mm")
row = []
for y0 in np.arange(-0.25, 0.25, 0.02):
    s = (Q[:, 1] >= y0) & (Q[:, 1] < y0 + 0.02)
    if s.sum() > 30: row.append((y0*1000+10, np.percentile(Q[s, 0], 2)*1000, s.sum()))
for y, x, n in row: print(f"  y {y:6.0f}  front x {x:6.1f}  (n {n})")
