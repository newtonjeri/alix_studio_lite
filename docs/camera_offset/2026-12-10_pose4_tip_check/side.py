"""The lid's left (+y) side in base_link: for each 40 mm band of x, the outermost y of the lid top, and a line fit."""
import json, sys, numpy as np
stem = sys.argv[1]
d = json.load(open(stem + '.json')); dep = np.load(stem + '_depth.npy').astype(float)
if dep.max() > 50: dep /= 1000.0
K = d['intrinsics']; T = np.array(d['camera_to_world'])
h, w = dep.shape; v, u = np.mgrid[0:h, 0:w]; z = dep; ok = z > 0.1
P = np.stack([(u-K['cx'])/K['fx']*z, (v-K['cy'])/K['fy']*z, z, np.ones_like(z)], -1)[ok] @ T.T
Q = P[(np.abs(P[:, 2] - 0.44) < 0.02) & (P[:, 0] > 0.3) & (P[:, 0] < 1.3) & (np.abs(P[:, 1]) < 0.4)]
xs, ys = [], []
for x0 in np.arange(0.46, 1.10, 0.04):
    s = (Q[:, 0] >= x0) & (Q[:, 0] < x0 + 0.04)
    if s.sum() > 50:
        y = np.percentile(Q[s, 1], 99.5); xs.append(x0 + 0.02); ys.append(y)
        print(f"  x {1000*(x0+0.02):6.0f}  left side y {1000*y:6.1f}  (n {s.sum()})")
xs, ys = np.array(xs), np.array(ys)
m = (xs > 0.58) & (xs < 0.86)
if m.sum() > 3:
    a, b = np.polyfit(xs[m], ys[m], 1); r = ys[m] - (a*xs[m] + b)
    print(f"  straight part x 0.58-0.86: slope {np.degrees(np.arctan(a)):.2f} deg, rms {1000*r.std():.1f} mm")
