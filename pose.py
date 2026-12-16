from collections import deque

import numpy as np


def rotation_matrix(delta):
    x, y, z = delta
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    angle = np.linalg.norm(delta) / np.pi
    return np.eye(3) + np.sinc(angle)*k + 0.5*np.sinc(angle/2)**2*(k @ k)


class Pose:
    def __init__(self, imu=None, snap_radius=0.05):
        imu = imu or {}
        # Convert factory offsets to equivalent counts at 8 g and 2000 deg/s.
        self.acc_gain = np.array(imu.get("acc_scale", [1, 1, 1])) * (imu.get("acc_range", 8) / 8)
        self.acc_offset = np.array(imu.get("acc_bias", [0, 0, 0])) * 4096 / 9.81
        self.gyro_gain = np.array(imu.get("gyro_scale", [1, 1, 1])) * (imu.get("gyro_range", 2000) / 2000)
        self.gyro_offset = np.rad2deg(imu.get("gyro_bias", [0, 0, 0])) * 32768 / 2000
        self.tilt_var = 0.0
        self.turned = False
        self.rotation = np.eye(3)
        self.position = np.zeros(3)
        self.snap_radius = snap_radius
        self.snapped = False
        self.peak = 0
        self.history = deque(maxlen=30)
        self.velocity = np.zeros(3)
        self.calibration = []
        self.still = 0
        self.duration = 0
        self.resting = False
        self.ready = False
        self.ticks = None

    def correct_tilt(self, dt):
        measured = self.rotation @ self.accel
        norm = np.linalg.norm(measured)
        if abs(norm - self.scale) > 0.04 * self.scale:
            return
        # Scalar Kalman gain for the two observable tilt axes.
        noise = self.acc_var * max(1, 0.036 / dt)
        gain = self.tilt_var / (self.tilt_var + noise)
        error = np.cross(measured, self.gravity) / (norm * self.scale)
        self.rotation = rotation_matrix(gain * error) @ self.rotation
        self.tilt_var *= 1 - gain

    def integrate(self, measured, dt):
        linear = (measured - self.gravity) * (9.81 / self.scale)
        self.duration += dt
        self.displacement += dt * (self.integral + 0.5 * linear * dt)
        self.integral += linear * dt
        self.position = self.position + dt * (self.velocity + 0.5 * linear * dt)
        self.velocity += linear * dt
        if self.duration > 1.5:
            self.velocity *= np.exp(-1.5 * dt)
        self.peak = max(self.peak, np.linalg.norm(self.position))

    def finish_move(self):
        # Zero endpoint velocities remove constant acceleration error. Gravity
        # observations at each end also constrain a linearly changing tilt error.
        t = self.duration
        damped = self.position - 0.75 * self.velocity
        if t < 4:
            delta = self.displacement - 0.5 * t * self.integral
            if self.turned:
                final_error = self.rotation @ self.accel - self.gravity
                delta += (final_error - self.initial_error) * (9.81 * t**2 / (12 * self.scale))
            # Blend toward the damped estimate as inertial uncertainty grows.
            weight = min(1.0, 4 - t)
            self.position = weight * (self.start + delta) + (1 - weight) * damped
        else:
            self.position = damped

        distance = np.linalg.norm(self.position)
        if distance < min(self.snap_radius, 0.2 * self.peak):
            self.position = np.zeros(3)
            self.snapped = True
            self.peak = 0

    def update(self, sample):
        accel = np.array(sample["accel"], dtype=float)
        gyro = np.array(sample["gyro"], dtype=float)
        accel = accel * self.acc_gain - self.acc_offset
        gyro = gyro * self.gyro_gain - self.gyro_offset
        ticks = int(sample["ticks"])
        dt = (ticks - self.ticks) % 2**32 / 48e6 if self.ticks is not None else 0
        self.ticks = ticks

        if not self.ready:
            if dt > 0.1 or np.linalg.norm(gyro) > 120 or not 3500 < np.linalg.norm(accel) < 4600:
                self.calibration.clear()
                return
            self.calibration.append((accel, gyro))
            if len(self.calibration) >= 250:
                data = np.array(self.calibration)
                if data[:, 0].std(0).max() > 55 or data[:, 1].std(0).max() > 30:
                    self.calibration.clear()
                    return
                self.gravity, self.bias = data.mean(0)
                self.scale = np.linalg.norm(self.gravity)
                self.acc_var = max(data[:, 0].var(0).mean() / self.scale**2, 1e-5)
                self.gyro_var = max(data[:, 1].var(0).mean() * np.deg2rad(2000 / 32768)**2, 1e-5)
                self.tilt_var = self.acc_var / len(data)
                self.accel = self.gravity.copy()
                self.anchor = self.gravity.copy()
                self.rate = np.zeros(3)
                self.resting = True
                self.ready = True
            return

        if dt > 0.1:
            self.velocity[:] = 0
            self.duration = self.still = 0
            self.rate[:] = 0
            self.accel = accel
            self.anchor = accel.copy()
            self.resting = True
            self.history.clear()
            self.peak = np.linalg.norm(self.position)
            self.snapped = False
            self.tilt_var = 0.01
            return
        if dt == 0:
            return

        # Smooth only the motion detector to preserve short acceleration impulses.
        alpha = 1 - np.exp(-dt / 0.018)
        self.accel += alpha * (accel - self.accel)
        self.rate += alpha * (gyro - self.bias - self.rate)
        rate = np.linalg.norm(self.rate)
        residual = np.linalg.norm(self.rotation @ self.accel - self.gravity)
        self.tilt_var += dt * (self.gyro_var * dt + (1e-6 if self.resting else 0.0001))
        if self.resting:
            if rate < 48 and np.linalg.norm(self.accel - self.anchor) < 75:
                self.history.append((dt, accel))
                self.bias += (1 - np.exp(-dt / 2)) * (gyro - self.bias)
                # Gravity constrains tilt only. Suppress gyro noise at rest.
                self.correct_tilt(dt)
                return
            self.turned = False
            self.snapped = False
            self.start = self.position.copy()
            self.displacement = np.zeros(3)
            self.integral = np.zeros(3)
            self.initial_error = self.rotation @ self.anchor - self.gravity
            # Recover the onset missed while the motion detector crossed its threshold.
            for step, raw in self.history:
                self.integrate(self.rotation @ raw, step)
            self.history.clear()
            self.resting = False
            self.still = 0

        # Gyroscope rates are in the moving sensor frame.
        delta = np.deg2rad((gyro - self.bias) * 2000 / 32768) * dt
        self.turned |= rate > 100
        mid = self.rotation @ rotation_matrix(delta / 2)
        self.rotation = self.rotation @ rotation_matrix(delta)
        self.integrate(mid @ accel, dt)

        quiet = rate < 35 and abs(np.linalg.norm(self.accel) - self.scale) < 100
        quiet = quiet and (residual < 45 or self.turned)
        self.still = self.still + dt if quiet else 0
        if self.still >= 0.22:
            self.finish_move()
            self.correct_tilt(self.still)
            self.velocity[:] = 0
            self.duration = 0
            self.anchor = self.accel.copy()
            self.resting = True
