"""Webots giriş noktası. Öğrenci projesindeki 2D sınıfları aynen kullanır."""
import math
import sys
from pathlib import Path

# Webots bu dosyayı kendi controller klasöründe başlatır.
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from controllers.go_to_goal import GoToGoalController
from controllers.pid import PIDController
from localization.odometry import Odometry
from localization.sensor_fusion import SensorFusion
from models.robot import Robot as Kinematics

R, TRACK, CPR = 0.0625, 0.380, 1000
ROUTE = [(2, 0), (2, -2), (0, -2), (0, 0)]
TOL = math.radians(0.5)


def wrap(angle):
    # +179 dereceden -179 dereceye geçiş +2 derece olarak okunur.
    return math.atan2(math.sin(angle), math.cos(angle))


class Feedback:
    def __init__(self, mode, dt, initial):
        self.mode, self.dt, self.last = mode, dt, initial
        self.kin = Kinematics(R, TRACK)
        self.odo = Odometry(R, TRACK, CPR)
        self.fusion = SensorFusion(R, CPR)
        self.nav = GoToGoalController()
        self.heading = PIDController(2.0, 0.0, 0.0)  # Sadece P aktif
        self.index = 0
        self.stable = 0.0
        self.speed = 0.0
        self.done = False
        self.event = ''

    def estimate(self, reading):
        # Kümülatif radyan -> bu adımda alınan kesirli encoder sayımı
        left, right, yaw = reading
        l0, r0, a0 = self.last
        self.last = reading
        dl = (left - l0) * CPR / math.tau
        dr = (right - r0) * CPR / math.tau
        # InertialUnit mutlak açı verir. Farktan ortalama açısal hızı bul.
        rate = wrap(yaw - a0) / self.dt
        self.odo.update(dl, dr)
        return self.fusion.update(dl, dr, rate, self.dt)

    def turn(self, t, theta):
        # Eski testin aynı 0.50 m hız profili, ardından geri beslemeli dönüş.
        if t < 3.0:
            return max(0, min(0.25, 0.5*t, 0.5*(2.5-t))), 0.0
        error = wrap(math.pi/2 - theta)
        if abs(error) <= TOL:
            # Motorları durdur. Ataletle toleranstan çıkarsa tekrar düzelt.
            self.stable += self.dt
            self.done = self.stable >= 0.4
            return 0.0, 0.0
        self.stable = 0.0
        # Hata önceden normalize edildi. PID içindeki target-current = error.
        omega = self.heading.update(error, 0.0, self.dt)
        return 0.0, max(-math.pi/4, min(math.pi/4, omega))

    def follow(self, pose):
        target = ROUTE[self.index]
        v, w = self.nav.compute(*pose, *target)
        if v == 0 and w == 0:
            self.event = f'WP{self.index+1} {target}'
            self.index += 1
            self.done = self.index == len(ROUTE)
            self.speed = 0.0
            return 0.0, 0.0
        # İleri hız artışını sınırla. Hedefe yaklaşırken hız hemen düşebilir.
        self.speed = min(v, self.speed + 0.5*self.dt)
        return self.speed, w

    def step(self, t, reading):
        self.event = ''
        pose = self.estimate(reading)
        if self.done:
            return 0.0, 0.0
        if t >= (15 if self.mode == 'turn' else 60):
            self.done = True
            self.event = 'TIMEOUT'
            return 0.0, 0.0
        v, w = self.turn(t, pose[2]) if self.mode == 'turn' else self.follow(pose)
        # Model RPM verir. Webots RotationalMotor rad/s kullanır.
        rpm = self.kin.inverse_kinematics(v, w)
        return tuple(n*math.tau/60 for n in rpm)


def main():
    from controller import Robot
    robot = Robot()
    ms = int(robot.getBasicTimeStep())
    mode = sys.argv[1] if len(sys.argv) > 1 else 'turn'
    if mode not in ('turn', 'route'):
        raise ValueError(mode)
    motors = [robot.getDevice(side+'_motor') for side in ('left', 'right')]
    left, right, imu, gps = [robot.getDevice(name) for name in
                             ('left_encoder', 'right_encoder', 'imu', 'gps')]
    for m in motors:
        m.setPosition(float('inf'))
        m.setVelocity(0.0)
    for s in (left, right, imu, gps):
        s.enable(ms)
    ctrl = None
    start = robot.getTime()
    end = None
    reported = False
    print('AMR feedback |', mode, flush=True)
    while robot.step(ms) != -1:
        now = robot.getTime()
        if now-start < 0.5 or reported:
            continue
        reading = (left.getValue(), right.getValue(), imu.getRollPitchYaw()[2])
        if not all(map(math.isfinite, reading)):
            for motor in motors:
                motor.setVelocity(0)
            raise ValueError('Invalid sensor data')
        if ctrl is None:
            ctrl = Feedback(mode, ms/1000, reading)
            t0 = now
        speeds = ctrl.step(now-t0, reading)
        if int(round((now - t0) / 0.008)) % 125 == 0:
            print(
                f"X: {ctrl.fusion.x:.2f} m | "
                f"Y: {ctrl.fusion.y:.2f} m | "
                f"Angle: {math.degrees(ctrl.fusion.theta):.1f} deg | "
                f"Left: {speeds[0]:.2f} rad/s | "
                f"Right: {speeds[1]:.2f} rad/s"
             )
        for motor, speed in zip(motors, speeds):
            motor.setVelocity(speed)
        # GPS yalnızca doğrulama için. Kontrolcüye GPS verisi gitmez.
        if ctrl.event or (ctrl.done and end is None):
            print(ctrl.event or 'TURN DONE', 'GPS:', [round(x,3) for x in gps.getValues()[:2]], flush=True)
        if ctrl.done and end is None:
            end = now + 0.5
        if end is not None and now >= end:
            f = ctrl.fusion
            xy = gps.getValues()[:2]
            target = (0.5, 0) if mode == 'turn' else ROUTE[-1]
            print(f'Fusion: {f.x:.3f}, {f.y:.3f} | GPS: {xy[0]:.3f}, {xy[1]:.3f} | '
                  f'Position error: {100*math.dist(xy,target):.2f} cm', flush=True)
            print(f'IMU turn: {math.degrees(f.theta):.2f} deg | '
                  f'Encoder turn: {math.degrees(ctrl.odo.theta):.2f} deg', flush=True)
            if mode == 'turn':
                print(f'Final angle error: {math.degrees(abs(wrap(math.pi/2-f.theta))):.3f} deg', flush=True)
            reported = True


if __name__ == '__main__':
    main()
