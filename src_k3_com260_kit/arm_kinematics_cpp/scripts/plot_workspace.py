#!/usr/bin/env python3
"""Plot the Cartesian samples computed by workspace_sampler."""
import sys
import matplotlib.pyplot as plt
import numpy as np

points = np.loadtxt(sys.argv[1], delimiter=",", skiprows=1)
fig = plt.figure(figsize=(10, 8))
ax = fig.add_subplot(111, projection="3d")
ax.scatter(points[:, 0], points[:, 1], points[:, 2], s=1, alpha=0.5)
ax.set(xlabel="X (m)", ylabel="Y (m)", zlabel="Z (m)", title="Arm workspace")
plt.show()
