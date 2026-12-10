"""Side-view animation of the half-car crossing a speed bump.

All vertical displacements (road, wheels, body heave, pitch) are multiplied by
EXAGGERATE so the suspension motion is visible; this is printed on the video.
Set EXAGGERATE = 1 for true scale.
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter, FFMpegWriter
from matplotlib.patches import Polygon, Circle
from dynamics import simulate, road_height, point_kinematics, points_of_interest, rot

EXAGGERATE = 3.0
FPS = 30
OUT = os.path.join(os.path.dirname(__file__), "..", "results")

res = simulate(n=4001)
p, sc = res["p"], res["sc"]
t_full = res["t"]
frames = np.arange(0, len(t_full), int(round(len(t_full)/(sc.t_end*FPS))))
k = EXAGGERATE
pts = points_of_interest(p)

# body silhouette in frame B (origin at CG, x forward, z up), CG at h_cg
sil = np.array([(-p.b-0.55, 0.38), (p.a+0.60, 0.38), (p.a+0.62, 0.62), (p.a+0.35, 0.80),
                (0.85, 0.88), (0.35, 1.30), (-0.85, 1.30), (-1.45, 0.88), (-p.b-0.58, 0.80)])
sil[:, 1] -= p.h_cg
window = np.array([(0.30, 0.86), (0.18, 1.22), (-0.80, 1.22), (-1.30, 0.88)])
window[:, 1] -= p.h_cg


def zigzag(p0, p1, n=7, amp=0.05):
    p0, p1 = np.asarray(p0), np.asarray(p1)
    d = p1 - p0; L = np.linalg.norm(d); u = d/L; nrm = np.array([-u[1], u[0]])
    s = np.linspace(0, 1, 2*n+3)
    off = np.zeros_like(s); off[2:-2:2] = amp; off[3:-2:2] = -amp
    return p0[None] + s[:, None]*d[None] + off[:, None]*nrm[None]


fig, ax = plt.subplots(figsize=(10, 4.2))
ax.set_aspect("equal")

xs_road = np.linspace(-6, 40, 4000)
road_y = k*road_height(xs_road, sc)
ax.fill_between(xs_road, -0.4, road_y, color="#6b6b6b", zorder=1)
ax.plot(xs_road, road_y, color="k", lw=1.5, zorder=2)

body = Polygon(sil, closed=True, fc="#4a78b5", ec="#1d3557", lw=1.5, zorder=5)
win = Polygon(window, closed=True, fc="#cfe8ff", ec="#1d3557", lw=1, zorder=6)
ax.add_patch(body); ax.add_patch(win)
tyre_f = Circle((0, 0), p.r_w, fc="#222", ec="k", zorder=4); tyre_r = Circle((0, 0), p.r_w, fc="#222", ec="k", zorder=4)
hub_f = Circle((0, 0), p.r_w*0.55, fc="#bbb", ec="k", zorder=4.1); hub_r = Circle((0, 0), p.r_w*0.55, fc="#bbb", ec="k", zorder=4.1)
for a_ in (tyre_f, tyre_r, hub_f, hub_r): ax.add_patch(a_)
spoke_f, = ax.plot([], [], "k", lw=2, zorder=4.2); spoke_r, = ax.plot([], [], "k", lw=2, zorder=4.2)
spr_f, = ax.plot([], [], color="#d62828", lw=2, zorder=7); spr_r, = ax.plot([], [], color="#d62828", lw=2, zorder=7)
dmp_f, = ax.plot([], [], color="#f77f00", lw=4, zorder=7); dmp_r, = ax.plot([], [], color="#f77f00", lw=4, zorder=7)
cg_dot, = ax.plot([], [], "wo", mec="k", ms=8, zorder=8)
head_dot, = ax.plot([], [], "o", color="#ffd166", mec="k", ms=7, zorder=8)
trail, = ax.plot([], [], color="#ffd166", lw=1, alpha=.8, zorder=3)
txt = ax.text(0.01, 0.95, "", transform=ax.transAxes, va="top", family="monospace", fontsize=9)
ax.text(0.99, 0.95, f"vertical motion shown ×{k:g}", transform=ax.transAxes, ha="right", va="top", fontsize=9)
ax.set_ylim(-0.4, 2.0); ax.set_yticks([]); ax.set_xlabel("x [m]")
head_hist = []


def update(i):
    q = res["q"][i]; t = t_full[i]
    z, th, zf, zr = q
    x_cg = sc.v*t
    cam = x_cg + 1.0
    ax.set_xlim(cam-5.2, cam+5.2)
    # body
    R = rot(k*th)                                    # rotation B->N
    Rm = np.array([[np.cos(k*th), -np.sin(k*th)], [np.sin(k*th), np.cos(k*th)]])  # nose-up
    cg = np.array([x_cg, p.h_cg + k*z])
    body.set_xy(sil @ Rm.T + cg); win.set_xy(window @ Rm.T + cg)
    # wheels (centre follows road/wheel displacement)
    xf_, xr_ = x_cg + p.a, x_cg - p.b
    cf = np.array([xf_, p.r_w + k*zf]); cr = np.array([xr_, p.r_w + k*zr])
    for tyre, hub, c in ((tyre_f, hub_f, cf), (tyre_r, hub_r, cr)):
        tyre.center = c; hub.center = c
    ang = -x_cg/p.r_w
    for sp, c in ((spoke_f, cf), (spoke_r, cr)):
        xs, ys = [], []
        for j in range(4):
            aj = ang + j*np.pi/2
            xs += [c[0]-0.55*p.r_w*np.cos(aj), c[0]+0.55*p.r_w*np.cos(aj), np.nan]
            ys += [c[1]-0.55*p.r_w*np.sin(aj), c[1]+0.55*p.r_w*np.sin(aj), np.nan]
        sp.set_data(xs, ys)
    # suspension: attach to body at (a,-.17)/( -b,-.17) in B, offset slightly to show spring + damper
    for off, c, sprl, dmpl, xb in ((0.0, cf, spr_f, dmp_f, p.a), (0.0, cr, spr_r, dmp_r, -p.b)):
        top = cg + Rm @ np.array([xb, 0.38 - p.h_cg + 0.12])
        sprl.set_data(*zigzag(top + [-0.10, 0], c + [-0.10, 0.0], amp=0.045).T)
        dmpl.set_data(*np.array([top + [0.10, 0], c + [0.10, 0]]).T)
    cg_dot.set_data([cg[0]], [cg[1]])
    head = cg + Rm @ np.array([p.seat_x, p.seat_z])
    head_dot.set_data([head[0]], [head[1]])
    head_hist.append(head.copy()); trail.set_data(*np.array(head_hist[-60:]).T)
    txt.set_text(f"t = {t:4.2f} s   v = {sc.v*3.6:.0f} km/h\nheave = {1e3*z:6.1f} mm   pitch = {np.degrees(th):5.2f}°")
    return []


anim = FuncAnimation(fig, update, frames=frames, blit=False)
fig.tight_layout()
anim.save(os.path.join(OUT, "half_car_animation.gif"), writer=PillowWriter(fps=FPS))
try:
    anim.save(os.path.join(OUT, "half_car_animation.mp4"), writer=FFMpegWriter(fps=FPS, bitrate=2500))
except Exception as e:
    print("mp4 skipped:", e)
update(frames[len(frames)//4])
fig.savefig(os.path.join(OUT, "animation_frame.png"), dpi=130)
print("animation saved,", len(frames), "frames")
