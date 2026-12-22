"""Physical consistency checks, without a flight controller."""
import math
from pathlib import Path
import tempfile

import numpy as np

from power import generate, properties, run


def verify(folder, label, speed, tilt=(0, 0), soc=1, dt=.001):
    props, data = run(folder / label, speed=speed, tilt=tilt, soc=soc, dt=dt)
    mass, center, tensor = props
    np.testing.assert_allclose(mass, 1.1, atol=1e-9)
    assert abs(center[0] - .012) <= .001 and abs(center[1]) < .0001
    axes = np.linalg.eigvalsh(tensor)
    assert axes[0] > 0 and axes[-1] < axes[:2].sum()
    np.testing.assert_allclose(data["dt"], dt)
    np.testing.assert_allclose(np.diff(data["t"]), dt)
    last = data[-1]
    assert np.all(np.diff(data["soc"]) <= 0) and min(data["soc"]) >= 0
    np.testing.assert_allclose(data["amps"] * data["volts"], data["power"], atol=1e-6)
    used = np.sum(data["amps"] * data["dt"])
    np.testing.assert_allclose((soc - last["soc"]) * 5040, used, rtol=.01, atol=1e-8)
    # Sample velocities before each physics update. Omit the final force interval.
    impulse = np.array([sum(data["wf"+k][:-1]) for k in "xyz"]) * dt
    impulse[2] -= 1.1 * 9.80665 * (.7 - dt)
    momentum = np.array([last["p"+k] for k in "xyz"])
    error = np.linalg.norm(momentum - impulse)
    print(f"{label}: impulse residual {error:.6f} N s, final {last['volts']:.4f} V,"
          f" {last['amps']:.4f} A, used {used:.6f} C, cutoff {last['cutoff']:.0f}")
    assert error <= .02
    if label in ("empty", "sag", "depleted"):
        trip = np.flatnonzero(data["cutoff"])[0]
        assert trip == 0 if label == "empty" else trip > 0
        assert np.all(data["cutoff"][trip:] == 1)
        for key in ("fx", "fy", "fz", "power", "amps"):
            assert np.all(data[key][trip:] == 0)
        return
    assert not np.any(data["cutoff"])
    if label == "drop":
        g = (last["vz"] - data["vz"][0]) / .699
        print("kg, neutral CG m, principal kg m^2, m/s^2", mass, center, axes, g)
        assert abs(g + 9.80665) <= .05
    for k, n, coeff, arm, angle in zip(
            ("m1", "m2", "m4"), speed, (1, 1, 1.5), (-.010, .010, -.012),
            (tilt[1], tilt[0], 90)):
        expected = coeff * (n / 1000)**2
        tail = data[-50:]
        np.testing.assert_allclose(tail[k+"_N"], expected, rtol=.02, atol=1e-6)
        np.testing.assert_allclose(tail[k+"_Nm"], expected * arm, rtol=.02, atol=1e-7)
        actual = np.rad2deg(np.arctan2(tail[k+"_z"], tail[k+"_x"]))
        print(f"  {k} {last[k+'_N']:.5f} N {last[k+'_Nm']:.6f} Nm {actual[-1]:.3f} deg")
        np.testing.assert_allclose(actual, angle, atol=2)
        if n:
            assert 0 < data[k+"_N"][40] < expected * .75
    if label == "front":
        assert abs(last["mx"]) < .0001 and abs(last["mz"]) < .0001
        assert last["volts"] < 16.6 and last["amps"] > 5
    if label.startswith("rear"):
        assert last["my"] > 0 and last["mz"] < 0
    return error


def main():
    if not __debug__:
        raise RuntimeError("Run without optimization")
    # Analytic inertia for two 1 kg unit cubes, centers two metres apart.
    _, _, inertia = properties([(1, (x, 0, 0), (1, 1, 1)) for x in (-1, 1)])
    np.testing.assert_allclose(inertia, np.diag([1/3, 7/3, 7/3]))
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        invalid = [dict(speed=v) for v in [(0, 0), (-1, 0, 0), (0, 2601, 0),
                                           (0, 0, math.inf), (math.nan, 0, 0)]]
        invalid += [dict(tilt=(0, 91)), dict(tilt=(-1, 0)), dict(soc=1.1),
                    dict(soc=-.1), dict(soc=math.nan), dict(dt=0)]
        for arguments in invalid:
            try:
                generate(folder, **arguments)
            except ValueError:
                continue
            raise AssertionError(arguments)
        print("Analytic inertia OK, rejected", len(invalid), "invalid inputs")
        verify(folder, "drop", (0, 0, 0))
        verify(folder, "front", (1600, 1600, 0))
        coarse = verify(folder, "rear", (0, 0, 1400))
        fine = verify(folder, "rear_half_step", (0, 0, 1400), dt=.0005)
        assert fine < coarse
        verify(folder, "split", (1600, 1600, 1400), (45, 90))
        verify(folder, "vertical", (1600, 1600, 1400), (90, 90))
        verify(folder, "empty", (1500, 0, 0), soc=0)
        verify(folder, "sag", (2600, 2600, 2600), soc=.25)
        verify(folder, "depleted", (0, 0, 0), soc=.00001)
    print("PASS MH03")


if __name__ == "__main__":
    main()
