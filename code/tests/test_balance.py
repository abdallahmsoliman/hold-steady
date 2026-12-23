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
