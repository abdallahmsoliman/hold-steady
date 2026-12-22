import numpy as np
import pytest

import cruise as sim

run = sim.CALCULATORS[0].run


def test_default_run_passes_every_check():
    result = run()
    assert all(c.ok for c in result.checks), [c.detail for c in result.checks]


@pytest.mark.parametrize("change", [{"mass": 1000}, {"mass": 1900}, {"target": 60, "start": 90}, {"grade": -2}])
def test_other_cars_and_targets_settle(change):
    result = run(**change)
    target = change.get("target", 100)
    assert result.data["log"][-1, 1] == pytest.approx(target, abs=1)


def test_proportional_only_leaves_an_error_on_the_hill_and_integral_removes_it():
    at_top = lambda log: abs(100 - log[int(0.69 * len(log)), 1])
    assert at_top(run(ki=0, start=100, seconds=200).data["log"]) > 1
    assert at_top(run(start=100, seconds=200).data["log"]) < 0.5


def test_no_windup_after_a_hill_the_engine_cannot_climb():
    log = run(power=40, grade=8, start=100, seconds=200).data["log"]
    assert log[:, 3].max() > 0.999      # the engine really was saturated
    assert log[:, 1].max() < 106


def test_throttle_stays_in_range():
    log = run(kp=5, ki=2).data["log"]
    assert log[:, 3].min() >= 0 and log[:, 3].max() <= 1


def test_resistance_terms():
    assert sim.resistance(0, 1000, 0.65, 0.01, 0) == pytest.approx(98.0665)
    assert sim.resistance(10, 1000, 0.5, 0, 0) == pytest.approx(30)
