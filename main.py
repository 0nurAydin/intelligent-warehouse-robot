import numpy as np
import matplotlib.pyplot as plt
import scipy

print("Intelligent Warehouse Robot")
print("Simulation environment ready!")
print("NumPy version:", np.__version__)
print("SciPy version:", scipy.__version__)

time = np.linspace(0, 5, 500)
speed = 100 * (1 - np.exp(-time))

plt.plot(time, speed)
plt.xlabel("Time (s)")
plt.ylabel("Speed (rpm)")
plt.title("Motor Simulation Test")
plt.grid()
plt.show()