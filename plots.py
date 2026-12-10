"""Generate time-history plots for the report."""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from dynamics import simulate, point_kinematics, points_of_interest, momentum, road_height

OUT = os.path.join(os.path.dirname(__file__), "..", "results")
os.makedirs(OUT, exist_ok=True)

res = simulate()
t, p, sc = res["t"], res["p"], res["sc"]
pts = points_of_interest(p)

# 1. generalised coordinates + road input
fig, ax = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
ax[0].plot(t, 1e3*res["q"][:, 0], label="body heave z")
ax[0].plot(t, 1e3*res["q"][:, 2], label="front wheel z_f", alpha=.7)
ax[0].plot(t, 1e3*res["q"][:, 3], label="rear wheel z_r", alpha=.7)
ax[0].plot(t, 1e3*road_height(sc.v*t + p.L, sc), "k--", lw=1, label="road under front tyre")
ax[0].set_ylabel("displacement [mm]"); ax[0].legend(fontsize=8)
ax[1].plot(t, np.degrees(res["q"][:, 1]), color="C3"); ax[1].set_ylabel("pitch angle [deg]")
ax[2].plot(t, np.degrees(res["qd"][:, 1]), color="C4"); ax[2].set_ylabel("pitch rate [deg/s]")
ax[2].set_xlabel("time [s]")
for a in ax: a.grid(alpha=.3)
fig.suptitle("Half-car response to a speed bump")
fig.tight_layout(); fig.savefig(f"{OUT}/generalized_coordinates.png", dpi=150); plt.close(fig)

# 2. kinematics of points of interest
fig, ax = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
for name, r in pts.items():
    pos, vel, acc = point_kinematics(res, r)
    ax[0].plot(t, 1e3*(pos[:, 1] - pos[0, 1]), label=name)
    ax[1].plot(t, vel[:, 1], label=name)
    ax[2].plot(t, acc[:, 1], label=name)
ax[0].set_ylabel("vertical position change [mm]")
ax[1].set_ylabel("vertical velocity [m/s]")
ax[2].set_ylabel("vertical accel. [m/s²]"); ax[2].set_xlabel("time [s]")
ax[0].legend(fontsize=8)
for a in ax: a.grid(alpha=.3)
fig.suptitle("Kinematics of points fixed in the body")
fig.tight_layout(); fig.savefig(f"{OUT}/point_kinematics.png", dpi=150); plt.close(fig)

# 3. momentum and energy
m = momentum(res)
fig, ax = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
ax[0].plot(t, m["linear_body"]); ax[0].set_ylabel("p_z body [kg m/s]")
ax[1].plot(t, m["angular_body"], color="C3"); ax[1].set_ylabel("H_G = I_y ω [kg m²/s]")
ax[2].plot(t, m["KE"], color="C2"); ax[2].set_ylabel("kinetic energy [J]"); ax[2].set_xlabel("time [s]")
for a in ax: a.grid(alpha=.3)
fig.suptitle("Momentum and kinetic energy (vertical-plane DOFs)")
fig.tight_layout(); fig.savefig(f"{OUT}/momentum_energy.png", dpi=150); plt.close(fig)

# 4. suspension deflection
fig, ax = plt.subplots(figsize=(8, 3.5))
df = res["q"][:, 0] + p.a*res["q"][:, 1] - res["q"][:, 2]
dr = res["q"][:, 0] - p.b*res["q"][:, 1] - res["q"][:, 3]
ax.plot(t, 1e3*df, label="front"); ax.plot(t, 1e3*dr, label="rear")
ax.set_xlabel("time [s]"); ax.set_ylabel("suspension deflection [mm]"); ax.legend(); ax.grid(alpha=.3)
fig.tight_layout(); fig.savefig(f"{OUT}/suspension_deflection.png", dpi=150); plt.close(fig)
print("plots saved to", os.path.abspath(OUT))
