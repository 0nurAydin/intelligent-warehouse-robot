from sensors.encoder import Encoder

encoder = Encoder(1000)

rpm = 100
dt = 0.01

for i in range(10):

    counts = encoder.measure(rpm, dt)

    print("Step:", i, "Counts:", counts)