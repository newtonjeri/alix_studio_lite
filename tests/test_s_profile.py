"""Optimization · Edit the .txt: the S profile (the user, 12 Dec): the region's path kept, its speed eased in and out."""
import numpy as np
import pytest

from alix_studio_lite.optimise import manual


def test_factors_ramp_up_hold_and_down():
    f = manual.s_profile_factors(201, ramp_pct=25, edge_pct=10)
    assert len(f) == 200
    assert f[0] == pytest.approx(0.1, abs=0.01) and f[-1] == pytest.approx(0.1, abs=0.01)
    assert np.all(np.diff(f[:50]) >= 0) and np.all(np.diff(f[-50:]) <= 0)       # rises, then falls: an S each end
    assert np.allclose(f[60:140], 1.0)                                          # the middle keeps the taught speed
    assert np.allclose(f, f[::-1])                                              # the same ramp at both ends


def test_region_keeps_path_and_ends_and_slows_the_edges():
    n = 401
    seg = np.linspace(0, 10000, n)[:, None].repeat(7, axis=1).astype(np.int64)  # one steady move, 10 deg in 2 s
    out, pos = manual.s_profile_region(seg, ramp_pct=25, edge_pct=10)
    assert np.array_equal(out[0], seg[0]) and np.array_equal(out[-1], seg[-1])  # joins the file exactly
    assert len(out) > n                                                         # slower ends: the region takes longer
    assert np.all(np.diff(out[:, 0]) >= 0)                                      # the path only goes forward
    v = np.diff(out[:, 0]) / 1000 / 0.005
    assert v[:5].mean() < 0.2 * v[len(v) // 2]                                  # starts slow ...
    assert v[len(v) // 2] == pytest.approx(5.0, abs=0.3)                        # ... full taught speed in the middle
    assert v[-5:].mean() < 0.2 * v[len(v) // 2]                                 # ... and ends slow


def test_bad_settings_are_refused():
    with pytest.raises(ValueError):
        manual.s_profile_factors(100, ramp_pct=60)
    with pytest.raises(ValueError):
        manual.s_profile_factors(100, edge_pct=0)
