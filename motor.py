class Motor:

    def __init__(self):

        self.speed = 0

    def update(self, control, load, dt):

        acceleration = control - self.speed - load

        self.speed += acceleration * dt

        return self.speed