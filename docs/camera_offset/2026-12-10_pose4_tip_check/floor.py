"""Floor plane in base_link from a frame: its height and tilt say how far the camera's transform is off (floor = z 0)."""
import json, sys, glob, numpy as np
for stem in sys.argv[1:]:
    d = json.load(open(stem + '.json')); dep = np.load(stem + '_depth.npy').astype(float)
    if dep.max() > 50: dep /= 1000.0
    K = d['intrinsics']; T = np.array(d['camera_to_world'])
    h, w = dep.shape; v, u = np.mgrid[0:h, 0:w]; z = dep; ok = z > 0.1
    P = (np.stack([(u-K['cx'])/K['fx']*z, (v-K['cy'])/K['fy']*z, z, np.ones_like(z)], -1)[ok] @ T.T)[:, :3]
    F = P[np.abs(P[:, 2]) < 0.08]
    A = np.c_[F[:, 0], F[:, 1], np.ones(len(F))]; c, *_ = np.linalg.lstsq(A, F[:, 2], rcond=None)
    tilt = np.degrees(np.arctan(np.hypot(c[0], c[1])))
    print(f"{stem[-48:]}  cam z {T[2,3]*1000:.0f}  floor z at (0.6,0) {(c[0]*0.6+c[2])*1000:6.1f} mm  tilt {tilt:.2f} deg  n {len(F)}")
