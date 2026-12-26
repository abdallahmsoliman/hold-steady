import math

import numpy as np
import pytest

import balance as sim

run = sim.CALCULATORS[0].run
PLANT = {"M": 0.35, "m": 0.75, "l": 0.09, "J": 0.004, "r": 0.0325, "stall": 0.45, "noload": 36.0}


def test_default_gains_pass_every_check():
    result = run()
    assert all(c.ok for c in result.checks), [c.detail for c in result.checks]


@pytest.mark.parametrize("change", [{"body": 0.6}, {"body": 0.95}, {"height": 75}, {"height": 110}, {"lean": -6}, {"push": -4}, {"noise": 2}])
def test_controller_tolerates_a_different_robot(change):
    assert run(**change).data["fell"] is None


def test_without_control_it_falls():
    assert run(kp=0, ki=0, kd=0, kv=0).data["fell"] is not None


def test_push_and_lean_are_symmetric_without_noise():
    a, b = run(lean=3, push=4, noise=0).data["log"], run(lean=-3, push=-4, noise=0).data["log"]
    assert np.abs(a[:, 1] + b[:, 1]).max() < 1.5   # gyro noise is the only difference


def test_model_forces():
    # Upright and at rest nothing moves; a forward drive tips the body backwards.
    assert sim.accelerations(0, 0, 0, 0, 0, PLANT) == (0, 0)
    dv, dw = sim.accelerations(0, 0, 0, 100, 0, PLANT)
    assert dv > 0 > dw
    # Released from a small lean it falls the way it leans.
    assert sim.accelerations(0, math.radians(2), 0, 0, 0, PLANT)[1] > 0


@pytest.mark.parametrize("body, height, wheel, stall, rpm", [(0.75, 90, 65, 0.45, 344), (0.5, 70, 65, 0.4, 300), (1.2, 120, 80, 0.8, 330), (0.9, 150, 100, 0.8, 250)])
def test_found_gains_hold_different_robots(body, height, wheel, stall, rpm):
    calc = {c.name: c for c in sim.CALCULATORS}["Find the gains"]
    r = calc.run(body=body, height=height, wheel=wheel, stall=stall, rpm=rpm)
    assert r.data["fell"] is None and max(r.data["poles"].real) < 0 and all(v > 0 for v in r.data["gains"].values()), r.data["gains"]


def test_quiet_motors_have_smaller_gains():
    g = lambda calm: sim.find_gains(0.75, 90, 65, 0.45, 344, calm)["kp"]
    assert g(0.3) > g(1) > g(5) > 0


COMPARE = {c.name: c for c in sim.CALCULATORS}["Robot against simulator"]


def as_log(log, every=8, time=True):
    return "Keep the robot still\nms,angle_deg,pwm,running\n" + "\n".join((f"{1000 * a[0] + 5000:.0f}," if time else "") + f"{a[2]:.3f},{a[3]:.0f},1" for a in log[::every])


def test_same_robot_gives_the_same_line():
    log, _ = sim.simulate(28, 120, 1.1, 0.018, 0.75, 90, 65, 0.45, 344, 0, 4, 0.0, 6.0, 3.0)
    r = COMPARE.run(log=as_log(log))
    assert r.data["gap"] < 0.1 and all(c.ok for c in r.checks), [c.detail for c in r.checks]


def test_old_log_without_time_is_read():
    log, _ = sim.simulate(28, 120, 1.1, 0.018, 0.75, 90, 65, 0.45, 344, 0, 4, 0.0, 6.0, 3.0)
    assert COMPARE.run(log=as_log(log, 20, False)).data["t"][10] == pytest.approx(1.0)


def test_different_robot_is_noticed():
    log, _ = sim.simulate(28, 120, 1.1, 0.018, 0.75, 90, 65, 0.45, 344, 0, 4, 0.0, 6.0, 3.0)
    wobble = log.copy()
    wobble[:, 2] += 4 * np.sin(8 * log[:, 0])
    assert not {c.name: c.ok for c in COMPARE.run(log=as_log(wobble)).checks}["Simulator is close to the robot"]


def test_time_to_come_back_by_hand():
    t = np.arange(0, 5, 0.1)
    angle = np.where((t >= 1) & (t < 2.05), 5.0, 0.5)
    assert sim.response(t, angle, 1.0) == pytest.approx((5.0, 1.1))


@pytest.mark.parametrize("text", ["", "hello", "1,2,3,1\n" * 30, "\n".join(f"{40 * i},1,2,0" for i in range(50))])
def test_bad_log_is_refused(text):
    with pytest.raises(sim.InputError):
        COMPARE.run(log=text)


def test_fall_is_explained():
    reason = lambda **k: {s.name: s.value for s in run(**k).steps}["Why it fell"]
    assert "not enough" in reason(stall=0.05) and "Kd is too big" in reason(kd=30) and "Kp is too small" in reason(kp=1, ki=0, kd=0, kv=0)
