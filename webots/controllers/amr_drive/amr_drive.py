"""AMR V1 — Webots üzerinden başlat. Düz git, dur, sola dön, dur."""
import math

R = 0.0625  # Tekerlek yarıçapı (m)
L = 0.380   # Tahrik tekerleklerinin merkez aralığı (m)


def profile(t, peak, ramp, hold):
    """Önce hızlan, sabit hızda kal, ardından yavaşla."""
    return peak * max(0.0, min(1.0, t / ramp, (2 * ramp + hold - t) / ramp))


def command(t):
    # 0.25 m/s hızla, rampalar dahil 0.50 m ileri hareket
    v = profile(t - 0.5, 0.25, 0.5, 1.5)
    # Pozitif açısal hız sola dönüş demek. Hedef açı pi/2 radyan.
    omega = profile(t - 3.5, math.pi / 4, 0.5, 1.5)
    # Ters kinematik. Webots motorlarına rad/s gönderiyoruz.
    return (v - omega * L / 2) / R, (v + omega * L / 2) / R


def main():
    from controller import Robot
    robot = Robot()
    dt = int(robot.getBasicTimeStep())
    motors = [robot.getDevice(s + '_motor') for s in ('left', 'right')]
    for motor in motors:
        motor.setPosition(float('inf'))  # Hız kontrol modu
        motor.setVelocity(0.0)
    # Bu sensörler sadece test sonucunu ölçer.
    gps, imu = robot.getDevice('gps'), robot.getDevice('imu')
    enc = [robot.getDevice(s + '_encoder') for s in ('left', 'right')]
    for sensor in [gps, imu, *enc]:
        sensor.enable(dt)

    start = robot.getTime()
    origin = None
    straight_done = finished = False
    print('AMR V1 | 0.50 m ileri, sonra 90 derece sola', flush=True)
    while robot.step(dt) != -1:
        t = robot.getTime() - start
        if t >= 0.4 and origin is None:
            origin = gps.getValues()[:2]
            yaw0 = imu.getRollPitchYaw()[2]
            e0 = [s.getValue() for s in enc]
        if t >= 3.3 and not straight_done:
            distance = math.dist(origin, gps.getValues()[:2])
            travel = [R * (s.getValue() - base) for s, base in zip(enc, e0)]
            print(f'GPS: {distance:.3f} m | Encoder L/R: {travel[0]:.3f} / {travel[1]:.3f} m', flush=True)
            straight_done = True
        if t >= 6.5 and not finished:
            angle = imu.getRollPitchYaw()[2] - yaw0
            angle = math.atan2(math.sin(angle), math.cos(angle))
            print(f'IMU: {math.degrees(angle):.1f} deg | Test tamamlandi. Motorlar durdu.', flush=True)
            finished = True
        if not finished:
            for motor, speed in zip(motors, command(t)):
                motor.setVelocity(speed)


if __name__ == '__main__':
    main()
