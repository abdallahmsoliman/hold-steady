"""Simulated balancing robot. The controller mirrors firmware/SelfBalancingRobot/balance.hpp."""
from __future__ import annotations

import math

import numpy as np
from scipy.linalg import solve_continuous_are

from calcsheet import Calculator, Field, Result

G, DT, SUB = 9.80665, 0.005, 10


class Balancer:
    def __init__(self, kp, ki, kd, kv, trim=0.0, tau=0.5, drive_time=0.35, max_lean=6.0, max_pwm=255.0):
        self.kp, self.ki, self.kd, self.kv = kp, ki, kd, kv
        self.trim, self.tau, self.drive_time, self.max_lean, self.max_pwm = trim, tau, drive_time, max_lean, max_pwm
        self.angle = self.integral = self.drive = 0.0

    def update(self, accel, rate, dt):
        a = self.tau / (self.tau + dt)
        self.angle = a * (self.angle + rate * dt) + (1 - a) * accel
        target = max(-self.max_lean, min(self.max_lean, -self.kv * self.drive))
        error = self.angle - self.trim - target
        base = self.kp * error + self.kd * rate
        following = self.integral + self.ki * error * dt
        raw = base + following
        if abs(raw) < self.max_pwm or raw * error < 0:
            self.integral = following
        pwm = max(-self.max_pwm, min(self.max_pwm, base + self.integral))
        self.drive += (pwm - self.drive) * dt / (self.drive_time + dt)
        return pwm


def accelerations(v, th, w, pwm, push, p):
    """Wheeled inverted pendulum. push acts at the centre of mass, forward positive."""
    force = 2 * p["stall"] * (pwm / 255 - v / p["r"] / p["noload"]) / p["r"] - 0.5 * v
    c, s, m, l = math.cos(th), math.sin(th), p["m"], p["l"]
    a = p["J"] + m * l * l
    r1, r2 = force + m * l * s * w * w, m * G * l * s + push * l
    det = (p["M"] + m) * a - (m * l * c)**2
    return (a * r1 - m * l * c * r2) / det, ((p["M"] + m) * r2 - m * l * c * r1) / det


def run(kp, ki, kd, kv, body, height, wheel, stall, rpm, lean, push, noise, seconds):
    plant = {"M": 0.35, "m": body, "l": height * 1e-3, "J": body * (height * 1e-3)**2 * 0.66, "r": wheel * 5e-4, "stall": stall, "noload": rpm * math.pi / 30}
    ctrl = Balancer(kp, ki, kd, kv)
    ctrl.angle = lean
    rng = np.random.default_rng(1)
    n = int(seconds / DT)
    log = np.zeros((n, 5))
    x = v = w = 0.0
    th, fell = math.radians(lean), None
    for i in range(n):
        t = i * DT
        pwm = ctrl.update(math.degrees(th) + rng.normal(0, noise), math.degrees(w) + rng.normal(0, 0.1), DT)
        log[i] = t, math.degrees(th), ctrl.angle, pwm, x
        kick = push if 0.5 * seconds <= t < 0.5 * seconds + 0.1 else 0.0
        for _ in range(SUB):
            av, aw = accelerations(v, th, w, pwm, kick, plant)
            v += av * DT / SUB
            w += aw * DT / SUB
            x += v * DT / SUB
            th += w * DT / SUB
        if abs(th) > math.radians(35):
            fell, log = t, log[:i + 1]
            break
    r = Result(data={"log": log, "fell": fell})
    after = log[log[:, 0] >= 0.5 * seconds]
    r.step("Largest lean", "max |θ|", float(np.abs(log[:, 1]).max()), "deg")
    if len(after):
        r.step("Largest lean after the push", "second half of the run", float(np.abs(after[:, 1]).max()), "deg")
    r.step("Distance from the start", "x at the end", float(log[-1, 4]), "m")
    r.step("Largest motor command", "255 is full power", float(np.abs(log[:, 3]).max()))
    settled = np.abs(log[-int(1 / DT):, 1])
    r.check("Stays up", fell is None, "balanced for the whole run" if fell is None else f"falls after {fell:.2f} s")
    if fell is None:
        r.check("Settles", settled.max() < 2, f"lean within {settled.max():.2f}° during the last second")
        r.check("Motors keep a reserve", np.mean(np.abs(log[:, 3]) >= 254) < 0.02, f"at full power {100*np.mean(np.abs(log[:, 3]) >= 254):.1f} % of the time")
    r.notes.append("Rigid body, no wheel slip, no gear backlash. Use the gains as a starting point and tune the real robot with the wheels lifted first.")

    def plot(fig):
        axes = fig.subplots(3, 1, sharex=True)
        axes[0].plot(log[:, 0], log[:, 2], color="#b9c7ce", label="Filter estimate")
        axes[0].plot(log[:, 0], log[:, 1], color="#0d6e8c", label="True lean")
        axes[0].legend(ncols=2, fontsize=8)
        axes[1].plot(log[:, 0], log[:, 3], color="#c4472b")
        axes[2].plot(log[:, 0], log[:, 4], color="#17242d")
        for ax, name in zip(axes, ("Lean [deg]", "PWM", "Position [m]")):
            ax.set_ylabel(name)
            ax.grid(alpha=0.25)
        axes[2].set_xlabel("Time [s]")
    r.plot = plot
    return r


def find_gains(body, height, wheel, stall, rpm, calm):
    """LQR: the best balance between a small lean and a quiet motor, for the straight-line model of the robot.

    The model is measured from the simulator itself, so both always agree. The four LQR gains are then
    rewritten as the Kp, Ki, Kd and Kv of the controller on the Arduino.
    """
    plant = {"M": 0.35, "m": body, "l": height * 1e-3, "J": body * (height * 1e-3)**2 * 0.66, "r": wheel * 5e-4, "stall": stall, "noload": rpm * math.pi / 30}
    small = 1e-5
    slope = lambda **k: [d / small for d in accelerations(*(k.get(x, 0.0) for x in ("v", "th", "w", "pwm")), 0.0, plant)]
    dv, dth, dw, du = (slope(**{x: small}) for x in ("v", "th", "w", "pwm"))
    a = np.array([[dv[0], dth[0], dw[0]], [0, 0, 1], [dv[1], dth[1], dw[1]]])             # state: speed, lean, turning speed
    b = np.array([[du[0]], [0], [du[1]]])
    q, rr = np.diag([1 / 0.4**2, 1 / math.radians(3)**2, 1 / math.radians(60)**2]), np.array([[calm / 80**2]])
    p = solve_continuous_are(a, b, q, rr)
    kv, kth, kw = (-(np.linalg.solve(rr, b.T @ p))[0]).tolist()
    kp, kd = kth * math.pi / 180, kw * math.pi / 180
    top = plant["r"] * plant["noload"] / 255                                                # speed for one PWM, when it rolls freely
    return {"kp": kp, "ki": 4 * kp, "kd": kd, "kv": max(0.0, kv * top / kp), "poles": np.linalg.eigvals(a + b @ np.array([[kv, kth, kw]])), "free": np.linalg.eigvals(a)}


def suggest(body, height, wheel, stall, rpm, calm, lean, push):
    gains = find_gains(body, height, wheel, stall, rpm, calm)
    numbers = {k: gains[k] for k in ("kp", "ki", "kd", "kv")}
    r = run(**numbers, body=body, height=height, wheel=wheel, stall=stall, rpm=rpm, lean=lean, push=push, noise=1.0, seconds=8.0)
    found = Result(checks=r.checks, plot=r.plot, data={**r.data, "gains": numbers, "poles": gains["poles"]})
    for key, unit in (("kp", "PWM/deg"), ("ki", "PWM/(deg·s)"), ("kd", "PWM/(deg/s)"), ("kv", "deg/PWM")):
        found.step(f"{key[0].upper()}{key[1:]}", "from the LQR gains" if key != "ki" else "4·Kp", numbers[key], unit)
    found.step("Without control it falls", "time to grow 2.7 times", 1 / max(gains["free"].real), "s")
    found.steps += r.steps
    found.notes += ["Copy these gains to the Balance tuner or to the Arduino code.", "Linear quadratic regulator, solved with SciPy, for the same model as the simulator. The integral part is a rule of thumb.", *r.notes]
    return found


F = Field
CALCULATORS = [
    Calculator("Balance tuner", "Self-balancing robot", "Tune the controller on a simulated robot before touching the real one. A push arrives at half time.",
               (F("kp", "Kp", "PWM/deg", 28, minimum=0), F("ki", "Ki", "PWM/(deg·s)", 120, minimum=0), F("kd", "Kd", "PWM/(deg/s)", 1.1, minimum=0),
                F("kv", "Kv, lean per average drive", "deg/PWM", 0.018, minimum=0), F("body", "Body mass", "kg", 0.75, above=0),
                F("height", "Centre of mass above axle", "mm", 90, above=0), F("wheel", "Wheel diameter", "mm", 65, above=0),
                F("stall", "Stall torque per motor", "N·m", 0.45, above=0), F("rpm", "No-load speed", "rpm", 344, above=0),
                F("lean", "Starting lean", "deg", 4, minimum=-30, maximum=30), F("push", "Push for 0.1 s", "N", 4),
                F("noise", "Accelerometer noise", "deg", 1, minimum=0), F("seconds", "Duration", "s", 8, minimum=2, maximum=30)),
               run, "Lagrangian model of a wheeled inverted pendulum."),
    Calculator("Find the gains", "Self-balancing robot", "Type the size of your robot, and get gains that hold it. They are tested in the simulator at once.",
               (F("body", "Body mass", "kg", 0.75, above=0), F("height", "Centre of mass above axle", "mm", 90, above=0), F("wheel", "Wheel diameter", "mm", 65, above=0),
                F("stall", "Stall torque per motor", "N·m", 0.45, above=0), F("rpm", "No-load speed", "rpm", 344, above=0),
                F("calm", "Quiet motors, 1 is normal", "", 1, minimum=0.1, maximum=20), F("lean", "Starting lean", "deg", 4, minimum=-30, maximum=30), F("push", "Push for 0.1 s", "N", 4)),
               suggest, "Linear quadratic regulator on a wheeled inverted pendulum."),
]
