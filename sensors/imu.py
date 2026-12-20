import random

class Gyroscope:

    def __init__(self, bias=0, noise_std=0):

        self.bias = bias
        self.noise_std = noise_std

    def measure(self, real_omega):

        noise = random.gauss(0, self.noise_std)

        measured_omega = (
            real_omega + self.bias + noise
        )

        return measured_omega