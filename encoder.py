class Encoder:

    def __init__(self, counts_per_rev):

        self.counts_per_rev = counts_per_rev #Encoder counts per revolution
        self.total_counts = 0.0
        self.previous_counts = 0

    def measure(self, rpm, dt):

        self.total_counts += (
            rpm / 60 * self.counts_per_rev * dt
        )

        current_counts = round(self.total_counts)

        delta_counts = current_counts - self.previous_counts

        self.previous_counts = current_counts

        return delta_counts