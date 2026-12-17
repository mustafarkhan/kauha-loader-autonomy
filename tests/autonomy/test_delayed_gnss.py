"""A late GNSS fix is matched with the estimate at its measurement time (kauha/autonomy/localization.py)."""
from __future__ import annotations

import numpy as np

from kauha.autonomy.localization import EKF


def _drive(age_s: float, pass_age: bool, seconds: float = 30.0, v: float = 2.5) -> tuple[float, int]:
    rng = np.random.default_rng(0)
    ekf = EKF()
    ekf.init(0.0, 0.0, 0.0, 0.02)
    dt, x, fixes, err = 0.025, 0.0, [], []
    for k in range(int(seconds / dt)):
        x += v * dt
        ekf.predict(v + rng.normal(0, 0.05), rng.normal(0, 0.003), dt)
        if k % 4 == 0:
            fixes.append(x)
            lag = int(round(age_s / 0.1))
            if len(fixes) > lag:
                gx = fixes[-1 - lag] + rng.normal(0, 0.02)
                ekf.update_gnss(gx, rng.normal(0, 0.02), 0.0, 0.02, 0.004, True,
                                age_s=age_s if pass_age else 0.0)
        err.append(abs(ekf.x[0] - x))
    return float(np.sqrt(np.mean(np.square(err[-400:])))), ekf.gnss_resets


def test_one_second_old_fixes_keep_the_estimate_when_their_age_is_used():
    rms, resets = _drive(1.0, pass_age=True)
    assert rms < 0.1 and resets == 0


def test_one_second_old_fixes_used_as_current_break_the_filter():
    rms, resets = _drive(1.0, pass_age=False)
    assert rms > 1.0 or resets > 5
