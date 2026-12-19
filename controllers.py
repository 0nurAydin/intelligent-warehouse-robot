class PIDController:

    def __init__(self, kp, ki, kd):

        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.integral = 0
        self.previous_error = None

    def update(self, target, current, dt):

        error = target - current

        self.integral += error * dt

        if self.previous_error is None:
            derivative = 0
        else:
            derivative = (error - self.previous_error) / dt

        control = (self.kp * error
                   + self.ki * self.integral
                   + self.kd * derivative)

        self.previous_error = error

        return control