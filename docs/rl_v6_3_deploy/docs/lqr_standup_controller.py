"""Springless stand-up (chassis-only). SI units, positive pitch tips the body forward."""

from dataclasses import dataclass
from math import atan2, hypot, sin, cos, radians
import numpy as np

NAMES = (
    "left_front_hip",
    "left_rear_hip",
    "right_front_hip",
    "right_rear_hip",
    "left_wheel",
    "right_wheel",
)
# XML stand key for the LQR reference, FK calibration and readiness gate.
NOM = np.array([0.425, -0.225, 0.425, -0.225])
# Training replaces the key with springless_equilibrium for the actor.
ACTOR_NOM = np.array(
    [0.4099213654084976, -0.24506667006953584, 0.4099375725125332, -0.24396352376926714]
)
FF = np.array([8.2129, -9.0951, 8.3367, -9.2452])
FOLD = np.array([-1.0, 1.0, -1.0, 1.0])
SIDE = np.array([1.0, 1.0, -1.0, -1.0])
RADIUS = 0.075
WHEEL_CAP = min(4.2, 0.31 * 15.8 * 0.85)
# Ascending powers of fold. Reproduced by the offline closed-chain calibration.
FK = np.array(
    [
        [0.53895, -1.73178, 0.16767, 0.15591, 0.01595, 0.23084, -0.16767],
        [0.03209, -0.02314, -0.0095, 0.00751, 0.00154, 0.00474, -0.00395],
        [0.36097, -0.26034, -0.10685, 0.08453, 0.01727, 0.05333, -0.04442],
        [0.0054, -0.03128, -0.00242, 0.00856, 0.00088, 0.00425, -0.00359],
        [0.29846, -0.22235, -0.09116, 0.07433, 0.01518, 0.04844, -0.04024],
    ]
)
DFK = FK[:, 1:] * np.arange(1, 7)

# Headless chassis-only constants (14.0695 kg 6-DOF bare chassis).
HEADLESS_MASS = 14.0695183231
HEADLESS_PEND_MASS = 13.5183183231
HEADLESS_IP = 0.23121797
HEADLESS_MG4 = HEADLESS_MASS * 9.81 / 4.0
HEADLESS_CX_OFF = 0.014113
HEADLESS_CZ_OFF = 0.041200
ACTOR_NOM_HEADLESS = np.array(
    [0.4264485633551278, -0.23181598381602894, 0.4264647705100985, -0.23071283760827294]
)
FF_HEADLESS = np.array(
    [6.907373484692932, -7.860543311407806, 7.06245333153565, -8.057183939105686]
)
FK_HEADLESS = np.array(
    [
        [0.53895, -1.73178, 0.16763, 0.15619, 0.01518, 0.23177, -0.16807],
        [0.03209, -0.02314, -0.0095, 0.00752, 0.00152, 0.00476, -0.00396],
        [0.36097, -0.26034, -0.10685, 0.0846, 0.01707, 0.05358, -0.04453],
        [0.00062, -0.03239, -0.00145, 0.00871, 0.00078, 0.0042, -0.00355],
        [0.26838, -0.21717, -0.08903, 0.073, 0.01471, 0.04799, -0.03977],
    ]
)
DFK_HEADLESS = FK_HEADLESS[:, 1:] * np.arange(1, 7)
K_HEADLESS = np.array(
    [
        [
            -1.0000000000000673,
            6.265428143834122e-13,
            -1.830960354783592e-12,
            1.7040024273856703e-12,
        ],
        [
            -3.860372124391053,
            1.8788657582683144,
            -4.855813659035821,
            4.003603707298043,
        ],
        [
            -17.118179472710995,
            -63.959030107557304,
            112.21486669779894,
            -87.81124387729577,
        ],
        [
            -3.6936472867120385,
            0.8818281911614081,
            -13.786324314369978,
            9.522503651804692,
        ],
    ]
)


def synthesize():
    """Rigid pendulum approximation. Input is total wheel torque.
    The wheel armatures contribute reflected translating inertia. Both
    wheel forces and the opposite pitch reaction enter the input column.
    """
    from scipy.linalg import solve_continuous_are

    grid = np.linspace(0.16, 0.45, 60)
    gains = []
    for length in grid:
        mass = 15.988963 - 2 * 0.2756
        matrix = np.array(
            [
                [15.988963 + 2 * (0.0045 + 0.000829653) / RADIUS**2, mass * length],
                [mass * length, 0.34307521 + mass * length**2],
            ]
        )
        A = np.zeros((4, 4))
        B = np.zeros((4, 1))
        A[0, 1] = A[2, 3] = 1.0
        A[[1, 3], 2] = np.linalg.solve(matrix, [0, mass * 9.81 * length])
        B[[1, 3], 0] = np.linalg.solve(matrix, [1 / RADIUS, -1])
        P = solve_continuous_are(A, B, np.diag([1.0, 8.0, 70.0, 4.0]), np.eye(1))
        gains.append((B.T @ P)[0])
    return np.polynomial.polynomial.polyfit(grid, gains, 3).T


# Offline fit, kept literal so the deployed module only needs NumPy.
K = np.array(
    [
        [
            -1.0000000000000175,
            2.146581549477962e-13,
            -9.235061108835953e-13,
            1.2058698545663249e-12,
        ],
        [
            -3.9144279369646187,
            1.9671557332601308,
            -4.9765553327177985,
            4.077628808373214,
        ],
        [-18.65647912361821, -69.26941480571976, 125.6047501100845, -99.10722338316613],
        [
            -4.428763756500718,
            2.9496665338210404,
            -17.249560224738875,
            11.858518973014123,
        ],
    ]
)


def limits(tau, dq, dw, *, hip_soft_limit=23.8):
    cap = np.empty(6)
    cap[:4] = np.minimum(
        hip_soft_limit, 26 * 0.96 * np.maximum(0, 1 - np.abs(dq) / 23.0383)
    )
    cap[4:] = WHEEL_CAP * np.maximum(0, 1 - np.abs(dw) / 61.35)
    return np.clip(tau, -cap, cap)


def actor_torque(action, q, dq, dw, dh=0.0, *, headless=True):
    """v5/v6 local PD endpoint. Hold the received action across live encoder ticks."""
    action, q, dq, dw = (np.asarray(x, dtype=float) for x in (action, q, dq, dw))
    if (action.shape, q.shape, dq.shape, dw.shape) != ((6,), (4,), (4,), (2,)):
        raise ValueError("Invalid actor command or encoder dimensions")
    if not np.isfinite(np.r_[action, q, dq, dw, dh]).all():
        raise ValueError("Invalid actor command or encoders")
    nom_a = ACTOR_NOM_HEADLESS if headless else ACTOR_NOM
    ff_a = FF_HEADLESS if headless else FF
    action = np.clip(action, -1, 1)
    target = nom_a + 0.35 * action[:4]
    mid = (target[::2] + target[1::2]) / 2
    half = np.clip(target[::2] - target[1::2], -1.20, 1.10) / 2
    target[::2], target[1::2] = mid + half, mid - half
    bias = ff_a * np.clip(1 - 2.4 * dh, 0.70, 1.30)
    hip = bias + 80 * (target - q) - 2.6 * dq
    return limits(np.r_[hip, 4.2 * action[4:]], dq, dw, hip_soft_limit=26.0)


@dataclass
class Output:
    tau_chassis: np.ndarray
    q_ref_hip: np.ndarray
    L0_est: float
    pitch_rad: float
    roll_rad: float
    v_est: float
    elapsed_s: float
    ready_for_rl_walk: bool


class LQRStandupController:
    """Instantiate at enable. delay is seconds PER direction, fixed at startup.
    step is a sampled torque controller. No simulation state is used.
    """

    def __init__(self, ramp_s=1.15, delay=0.0, headless=True):
        if ramp_s <= 0 or not 0 <= delay <= 0.020:
            raise ValueError("Invalid ramp or transport delay")
        self.delay = delay
        self.headless = bool(headless)
        if self.headless:
            self._fk, self._dfk, self._k = FK_HEADLESS, DFK_HEADLESS, K_HEADLESS
            self._mg4 = HEADLESS_MG4
            self._cx_off, self._cz_off = HEADLESS_CX_OFF, HEADLESS_CZ_OFF
            self._m_ratio = HEADLESS_MASS / HEADLESS_PEND_MASS
            self._ip_scale = 1.0
            self._m_scale = 1.0
        else:
            self._fk, self._dfk, self._k = FK, DFK, K
            self._mg4 = 39.21
            self._cx_off, self._cz_off = 0.0114, 0.0173
            self._m_ratio = 15.988963 / 15.437763
            self._ip_scale = 1.0
            self._m_scale = 1.0
        self.start = self.since = None
        self.ramp_s = ramp_s
        self.elapsed = self.x = self.stable = 0.0

    def step(self, up_in_body, gyro_body, q_hip, dq_hip, dq_wheel, dt):
        if not 0 < dt <= 0.020001:
            raise ValueError("Invalid control period")
        ux, uy, uz = up_in_body
        gx, gy, gz = gyro_body
        pitch = atan2(-ux, hypot(uy, uz))
        roll = atan2(uy, uz)
        q, dq, dw = map(np.asarray, (q_hip, dq_hip, dq_wheel))
        if (
            not np.isfinite(np.r_[q, dq, dw, up_in_body, gyro_body]).all()
            or np.linalg.norm(up_in_body) < 0.5
        ):
            raise ValueError("Invalid sensor packet")
        # Complementary attitude and joint estimates use measured rates.
        if self.start is None:
            self.prev = q.copy(), -dq.copy(), pitch, roll, -gx, -gy
        qp, dqp, pp, rp, gxp, gyp = self.prev
        q = q + 0.82 * (qp + 0.5 * dt * (dqp + dq) - q)
        pitch += 0.88 * (pp + 0.5 * dt * (gyp + gy) - pitch)
        roll += 0.88 * (rp + 0.5 * dt * (gxp + gx) - roll)
        self.prev = q.copy(), dq.copy(), pitch, roll, gx, gy
        imu_pitch, imu_gy = pitch, gy
        if self.start is None:
            self.start = q.copy()
            # At high tilt and deep fold the belly can support the chassis
            # before the wheels touch. Latch an encoder/attitude-only proxy.
            self.unloaded = (q - NOM) @ FOLD / 4 > 0.78 and abs(pitch) > 0.09
        u = min(1.0, self.elapsed / self.ramp_s)
        ref = self.start + (NOM - self.start) * u * u * (3 - 2 * u)
        dref = (NOM - self.start) * 6 * u * (1 - u) / self.ramp_s
        # Decompose the hip encoders into mean swing, fold and L/R errors.
        f = np.clip((q - NOM) @ FOLD / 4, -0.08, 0.9)
        a = np.mean(q - NOM)
        df = dq @ FOLD / 4
        da = np.mean(dq)
        if self.elapsed == 0.0:
            self.pending = [np.zeros(6) for _ in range(round(2 * self.delay / dt))]
        b = (q - NOM) @ SIDE / 4
        db = dq @ SIDE / 4
        y = (q - NOM) @ (SIDE * FOLD) / 4
        dy = dq @ (SIDE * FOLD) / 4
        wheel = np.mean(dw)
        # Short-horizon delay predictor. Empirical 20 ms velocity increments
        # per unit modal torque from XML step responses at several folds.
        # tc/tf subtract virtual-work gravity, tp is the toppling moment / 4.
        # At startup the observation FIFO repeats the first sample.
        for prev in self.pending[max(0, round((self.delay - self.elapsed) / dt)) :]:
            f = np.clip(f, -0.08, 0.93)
            shin, x, z, cx, cz = np.polynomial.polynomial.polyval(f, self._fk.T)
            ds, dx, dz, dcx, dcz = np.polynomial.polynomial.polyval(f, self._dfk.T)
            tc = np.mean(prev[:4]) + self._mg4 * (self._cx_off + cx + (cz + self._cz_off) * (pitch + a))
            tp = self._mg4 * (cx + (cz + self._cz_off) * a + cz * pitch)
            tf = prev[:4] @ FOLD / 4 - self._mg4 * dcz
            tw = np.mean(prev[4:])
            tb = prev[:4] @ SIDE / 4 + self._mg4 * z * b
            ty = prev[:4] @ (SIDE * FOLD) / 4
            tr = 0.5 * (prev[4] - prev[5])
            h = dt / 0.02
            j = 0.48 + 0.48 * f * f
            wheel_coupling = 0.35 + 0.33 * f
            n = 0.082 - 0.11 * f + 0.27 * f**3
            dpitch = h * self._ip_scale * (0.37 * (tp - tc) + 0.03 * tf - 0.015 * tw)
            dcommon = h * (
                self._m_scale * j * tc
                - self._ip_scale * 0.37 * tp
                - 0.02 * tf
                - self._m_scale * wheel_coupling * tw
            )
            dfold = h * self._m_scale * (n * tf - 0.03 * tc + 0.03 * tp + 0.04 * tw)
            dside = h * self._m_scale * ((j - 0.30) * tb - wheel_coupling * tr)
            dtrim = h * self._m_scale * (n * 0.46 * ty)
            wheel += h * (
                -(0.6 + 0.65 * f) * self._m_scale * tc
                + (0.6 + 0.65 * f) * self._ip_scale * tp
                + 2 * tw
            )
            pitch += dt * (gy + 0.5 * dpitch)
            gy += dpitch
            a += dt * (da + 0.5 * dcommon)
            da += dcommon
            f += dt * (df + 0.5 * dfold)
            df += dfold
            b += dt * (db + 0.5 * dside)
            db += dside
            y += dt * (dy + 0.5 * dtrim)
            dy += dtrim
        pred = NOM + a + f * FOLD + b * SIDE + y * (SIDE * FOLD)
        dpred = da + df * FOLD + db * SIDE + dy * (SIDE * FOLD)
        shin, x, z, cx, cz = np.polynomial.polynomial.polyval(f, self._fk.T)
        ds, dx, dz, dcx, dcz = np.polynomial.polynomial.polyval(f, self._dfk.T)
        # L0 is the effective COM lever, not the chassis origin's height.
        # Hip-fixed mass offsets do not rotate with the legs.
        L0 = (
            ((cz + self._cz_off) * cos(a) - (cx + self._cx_off) * sin(a) - self._cz_off)
            * self._m_ratio
        )
        # Convert relative wheel speed to ground speed via absolute shin
        # rate, then differentiate axle-to-base displacement in the world.
        angle = a + pitch
        vw = RADIUS * (wheel + gy + da + (1 + ds) * df)
        v = (
            vw
            + (gy + da) * (z * cos(angle) - x * sin(angle))
            + (dx * cos(angle) + dz * sin(angle)) * df
        )
        self.x += dt * (vw - 1.8 * self.x)
        k = np.polynomial.polynomial.polyval(np.clip(L0, 0.16, 0.45), self._k.T)
        theta = pitch + (cx + (cz + self._cz_off) * a) / cz
        soft = np.clip((f - 0.45) / 0.35, 0.0, 1.0)
        omega = (
            gy
            + (1 - 0.25 * soft) * da * (1 + self._cz_off / cz)
            + df * (dcx * cz - cx * dcz) / (cz * cz)
        )
        drive = -(0.44 - 0.08 * soft) * (k @ [self.x, vw, theta, omega])
        # Differential wheel effort damps yaw and trims L/R swing.
        turn = 0.16 * gz + 2.5 * b + 0.08 * db
        # VMC: d(m g h)/d(fold) shared between four hip motors. The
        # common torque supports the horizontal COM offset. The regulator
        # adds modal impedance, roll leveling and stagger suppression.
        bias = self._mg4 * dcz
        common = -self._mg4 * (cx + self._cx_off + (cz + self._cz_off) * (pitch + a))
        hip = (
            bias * FOLD
            + common
            + 20 * (ref - pred)
            + 0.85 * (dref - dpred)
            + FOLD * (25 * (ref - pred) @ FOLD / 4 + 2.0 * (dref - dpred) @ FOLD / 4)
            + SIDE * FOLD * (3 * roll + 0.3 * gx)
            - SIDE * (24 * b + 0.5 * db)
        )
        if self.unloaded:
            weight = min(1.0, self.elapsed / 0.09)
            hip *= 0.27 + 0.73 * weight
            drive *= 0.1 + 0.9 * weight
        tau = limits(np.r_[hip, drive + turn, drive - turn], dq, dw)
        if self.pending:
            self.pending.pop(0)
            self.pending.append(tau)
        pitch, gy = imu_pitch, imu_gy
        ok = (
            abs(pitch) < radians(5)
            and abs(roll) < radians(5)
            and max(abs(gx), abs(gy)) < 0.4
            and abs(v) < 0.25
            and max(abs(q - NOM)) < 0.08
            and max(abs(np.asarray(q_hip) - NOM)) < 0.08
        )
        if not ok or self.elapsed < self.ramp_s:
            self.stable = 0.0
            self.since = None
        elif self.since is None:
            self.since = self.elapsed
        else:
            self.stable = self.elapsed - self.since
        # First-order wheel stagger from the two leg displacement Jacobians.
        result = Output(
            tau,
            ref,
            L0,
            pitch,
            roll,
            v,
            self.elapsed,
            bool(
                self.elapsed >= self.ramp_s
                and self.stable >= 0.30 - 1e-10
                and abs(2 * (z * b + dx * y)) < 0.009
            ),
        )
        self.elapsed += dt
        return result


class WalkHistory:
    """Push once per 20 ms actor tick, oldest first. Use the actual previous
    applied chassis command and its corresponding sensors, not future torque.
    """

    def __init__(self, headless=True):
        from collections import deque

        self.headless = bool(headless)
        self._actor_nom = ACTOR_NOM_HEADLESS if self.headless else ACTOR_NOM
        self._ff = FF_HEADLESS if self.headless else FF
        self.frames = deque(maxlen=5)
        self.last = np.zeros(6)

    def push(self, up, gyro, q, dq, dw, command=(0.0, 0.0, 0.0)):
        vx, wz, dh = command
        frame = np.r_[
            np.asarray(gyro) * 0.25,
            up,
            vx,
            0.5 * wz,
            10 * dh,
            np.asarray(q) - self._actor_nom,
            np.asarray(dq) * 0.12,
            np.asarray(dw) * 0.05,
            0.0,
            1.0,
            0.0,
            0.0,
            self.last,
        ]
        if frame.size != 29 or not np.isfinite(frame).all():
            raise ValueError("Invalid actor frame")
        self.frames.append(np.clip(frame, -20, 20).astype(np.float32))
        return np.concatenate(self.frames) if len(self.frames) == 5 else None

    def record_applied(self, tau, q, dq):
        # Invert v5/v6 at zero command to express stand torque as a prior action.
        residual = (np.asarray(tau[:4]) - self._ff + 2.6 * np.asarray(dq)) / 80 + (
            np.asarray(q) - self._actor_nom
        )
        self.last = np.clip(np.r_[residual / 0.35, np.asarray(tau[4:6]) / 4.2], -1, 1)


def blend_walk(stand_tau, walk_tau, since_switch, dq, dw, duration=0.20):
    """Both endpoints remain live. First sample equals the stand command."""
    u = np.clip(since_switch / duration, 0, 1)
    s = u * u * (3 - 2 * u)
    return limits((1 - s) * np.asarray(stand_tau) + s * np.asarray(walk_tau), dq, dw)
