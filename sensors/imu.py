import random


class Gyroscope:

    def __init__(self, bias=0, noise_std=0):

        self.bias = bias
        self.noise_std = noise_std
        self.estimated_bias = 0

    def measure(self, real_omega):

        noise = random.gauss(0, self.noise_std)

        measured_omega = (
            real_omega + self.bias + noise
        )

        return measured_omega

    def calibrate(self, samples=500):

        total = 0

        for i in range(samples):
            total += self.measure(0)

        self.estimated_bias = total / samples

        return self.estimated_bias

    def correct(self, measured_omega):

        return measured_omega - self.estimated_bias