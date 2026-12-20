from sensors.imu import Gyroscope

gyro = Gyroscope(bias=0.01, noise_std=0.005)

real_omega = 0

for i in range(10):

    measured = gyro.measure(real_omega)

    print("Real:", real_omega,
          "Measured:", round(measured, 5))