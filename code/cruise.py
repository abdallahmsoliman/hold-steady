"""Longitudinal car model with a PI cruise controller that mirrors cruise.hpp."""
from __future__ import annotations

import math

import numpy as np

from calcsheet import Calculator, Field, InputError, Result

G, DT = 9.80665, 0.05
clamp = lambda v, lo, hi: max(lo, min(hi, v))


class CruisePI:
    def __init__(self, kp, ki, speed, throttle, ramp=3.0):
        self.kp, self.ki, self.ramp = kp, ki, ramp
        self.reference, self.integral = speed, throttle

    def update(self, target, speed, dt):
        self.reference += clamp(target - self.reference, -self.ramp * dt, self.ramp * dt)
        error = self.reference - speed
        following = self.integral + self.ki * error * dt
        raw = self.kp * error + following
        if (raw < 1 or error < 0) and (raw > 0 or error > 0):
            self.integral = clamp(following, 0, 1)
        return clamp(self.kp * error + self.integral, 0, 1)


def resistance(v, mass, cda, crr, grade):
    angle = math.atan(grade)
    return 0.5 * 1.2 * cda * v * v + mass * G * (crr * math.cos(angle) + math.sin(angle))


def max_force(v, force, power):
    return min(force, power / max(v, 1.0))


def simulate(kp, ki, start, target, grade, mass, cda, crr, power, seconds):
    limit, power = 4500.0, power * 1e3
    v = start / 3.6
    hold = clamp(resistance(v, mass, cda, crr, 0) / max_force(v, limit, power), 0, 1)
    ctrl, force = CruisePI(kp, ki, start, hold), hold * max_force(v, limit, power)
    n = int(seconds / DT)
    log = np.zeros((n, 5))
    for i in range(n):
        t = i * DT
        slope = grade / 100 if 0.35 * seconds <= t < 0.7 * seconds else 0.0
        throttle = ctrl.update(target, v * 3.6, DT)
        log[i] = t, v * 3.6, ctrl.reference, throttle, slope * 100
        force += (throttle * max_force(v, limit, power) - force) * DT / 0.4      # engine lag
        v = max(0.0, v + DT * (force - resistance(v, mass, cda, crr, slope)) / mass)
    hill = (log[:, 0] >= 0.35 * seconds) & (log[:, 0] < 0.7 * seconds)
    vt = target / 3.6
    needed = resistance(vt, mass, cda, crr, grade / 100) * vt / 1e3
    r = Result(data={"log": log})
    r.step("Power to hold the target, flat road", "(½ρC_dA·v² + C_rr·m·g)·v", resistance(vt, mass, cda, crr, 0) * vt / 1e3, "kW")
    r.step("Power to hold the target, on the hill", "add m·g·sin θ", needed, "kW")
    r.step("Largest overshoot", "max(v) − max(start, target)", max(0.0, float(log[:, 1].max() - max(start, target))), "km/h")
    dip = target - float(log[hill, 1].min()) if grade >= 0 else float(log[hill, 1].max()) - target
    r.step("Largest error on the hill", "|target − v|", max(0.0, dip), "km/h")
    final = float(log[-1, 1])
    r.step("Final speed", "", final, "km/h")
    r.check("Enough power for the hill", needed <= power / 1e3, f"{needed:.0f} kW needed, {power/1e3:.0f} kW available")
    r.check("Hill error below 5 km/h", dip < 5, f"{max(0.0, dip):.1f} km/h")
    r.check("Returns to the target", abs(final - target) < 1, f"{final:.1f} km/h against {target:g} km/h")
    r.notes.append("No gears and no braking: on a steep descent the car can run faster than the target, as a basic cruise control would.")

    def plot(fig):
        axes = fig.subplots(2, 1, sharex=True)
        axes[0].plot(log[:, 0], log[:, 2], "--", color="#8a979e", label="Reference")
        axes[0].plot(log[:, 0], log[:, 1], color="#0d6e8c", lw=2.5, label="Speed")
        axes[1].plot(log[:, 0], 100 * log[:, 3], color="#c4472b")
        axes[0].set_ylabel("Speed [km/h]")
        axes[1].set(ylabel="Throttle [%]", xlabel="Time [s]", ylim=(-2, 102))
        for ax in axes:
            ax.axvspan(0.35 * seconds, 0.7 * seconds, color="#17242d", alpha=0.07, label="Hill")
            ax.grid(alpha=0.25)
        axes[0].legend(ncols=3, fontsize=8)
    r.plot = plot
    return r


F = Field
CALCULATORS = [
    Calculator("Cruise tuner", "Cruise control", "Change the target speed, drive over a hill and tune the controller.",
               (F("kp", "Kp", "1/(km/h)", 0.06, minimum=0), F("ki", "Ki", "1/(km/h·s)", 0.012, minimum=0), F("start", "Starting speed", "km/h", 80, minimum=30, maximum=130),
                F("target", "Target speed", "km/h", 100, minimum=30, maximum=130), F("grade", "Hill grade", "%", 5, minimum=-15, maximum=15),
                F("mass", "Mass", "kg", 1400, above=0), F("cda", "Drag area C_d·A", "m²", 0.65, above=0), F("crr", "Rolling resistance", "", 0.011, minimum=0),
                F("power", "Engine power", "kW", 85, above=0), F("seconds", "Duration", "s", 120, minimum=20, maximum=600)),
               simulate, "Longitudinal vehicle dynamics with a PI controller."),
]
