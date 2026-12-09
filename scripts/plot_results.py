
import pandas as pd
import matplotlib.pyplot as plt

data = pd.read_csv("results/trajectory.csv")

plt.figure(figsize=(9, 7))

plt.plot(
    data["x"],
    data["y"],
    label="Reference trajectory",
    linewidth=2
)

plt.scatter(
    data["x"].iloc[0],
    data["y"].iloc[0],
    color="green",
    label="Start",
    zorder=3
)

plt.xlabel("X position [m]")
plt.ylabel("Y position [m]")

plt.title("Figure-Eight Reference Trajectory")

plt.axis("equal")
plt.grid(True)
plt.legend()

plt.tight_layout()
plt.savefig("results/figure_eight.png", dpi=200)

plt.show()
