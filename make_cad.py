"""Generate a simplified half-car CAD mesh (ASCII STL) + a preview render.

This is a *parametric stand-in* produced with code.  For the course you should
rebuild / replace it with your own Fusion360 / SolidWorks model (or a credited
GrabCAD model) and read the real mass, CG and inertia from the CAD tool, then
update src/params.py.  Dimensions here match src/params.py geometry.
All units: metres.
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

HERE = os.path.dirname(__file__)
TRIS = []   # list of (3,3) arrays


def box(x0, x1, y0, y1, z0, z1):
    v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])
    faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
             (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    TRIS.extend(v[list(f)] for f in faces)


def prism_side(poly_xz, y0, y1):
    """Extrude a convex side-view polygon (x,z) along y."""
    n = len(poly_xz)
    for i in range(1, n - 1):                       # caps (fan, convex)
        a, b, c = poly_xz[0], poly_xz[i], poly_xz[i + 1]
        TRIS.append(np.array([[a[0], y0, a[1]], [c[0], y0, c[1]], [b[0], y0, b[1]]]))
        TRIS.append(np.array([[a[0], y1, a[1]], [b[0], y1, b[1]], [c[0], y1, c[1]]]))
    for i in range(n):                              # side walls
        a, b = poly_xz[i], poly_xz[(i + 1) % n]
        p0, p1 = [a[0], y0, a[1]], [b[0], y0, b[1]]
        p2, p3 = [b[0], y1, b[1]], [a[0], y1, a[1]]
        TRIS.append(np.array([p0, p1, p2])); TRIS.append(np.array([p0, p2, p3]))


def wheel(xc, yc, zc, r, w, n=32):
    """Cylinder with axis along y."""
    ang = np.linspace(0, 2*np.pi, n, endpoint=False)
    for i in range(n):
        a0, a1 = ang[i], ang[(i + 1) % n]
        p = lambda a, y: [xc + r*np.cos(a), y, zc + r*np.sin(a)]
        TRIS.append(np.array([p(a0, yc-w/2), p(a1, yc-w/2), p(a0, yc+w/2)]))
        TRIS.append(np.array([p(a1, yc-w/2), p(a1, yc+w/2), p(a0, yc+w/2)]))
        TRIS.append(np.array([[xc, yc-w/2, zc], p(a1, yc-w/2), p(a0, yc-w/2)]))
        TRIS.append(np.array([[xc, yc+w/2, zc], p(a0, yc+w/2), p(a1, yc+w/2)]))


# ---- geometry (origin: ground below the CG, x forward, z up) --------------
a, b, r_w, W = 1.20, 1.50, 0.32, 1.80           # CG->axles, wheel radius, track
L = a + b
xf, xr = a, -b
zg = 0.55                                       # CG height
# sedan side silhouette (x relative to CG, z above ground)
sil = [(-b-0.55, 0.38), (a+0.60, 0.38), (a+0.62, 0.62), (a+0.35, 0.80),
       (0.85, 0.88), (0.35, 1.30), (-0.85, 1.30), (-1.45, 0.88), (-b-0.58, 0.80)]
prism_side(sil, -W/2 + 0.10, W/2 - 0.10)
box(xf-0.05, xf+0.05, -W/2-0.05, W/2+0.05, r_w-0.03, r_w+0.03)   # front axle
box(xr-0.05, xr+0.05, -W/2-0.05, W/2+0.05, r_w-0.03, r_w+0.03)   # rear axle
for xc in (xf, xr):
    for yc in (-W/2, W/2):
        wheel(xc, yc, r_w, r_w, 0.22)


def write_stl(path):
    with open(path, "w") as f:
        f.write("solid half_car\n")
        for t in TRIS:
            n = np.cross(t[1]-t[0], t[2]-t[0]); nn = np.linalg.norm(n)
            n = n/nn if nn > 0 else n
            f.write(f"  facet normal {n[0]:.6f} {n[1]:.6f} {n[2]:.6f}\n    outer loop\n")
            for v in t:
                f.write(f"      vertex {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
            f.write("    endloop\n  endfacet\n")
        f.write("endsolid half_car\n")


if __name__ == "__main__":
    write_stl(os.path.join(HERE, "half_car.stl"))
    fig = plt.figure(figsize=(9, 5))
    ax = fig.add_subplot(111, projection="3d")
    pc = Poly3DCollection(TRIS, facecolor="#4a78b5", edgecolor="#1d3557", linewidths=0.15, alpha=0.30)
    ax.add_collection3d(pc)
    # mark CG, front/rear mounts, driver head
    pts = {"G": (0, 0, zg), "F": (a, 0, 0.45), "R": (-b, 0, 0.45), "H": (0.2, 0, zg+0.55)}
    for k, (x, y, z) in pts.items():
        ax.scatter([x], [y], [z], color="red", s=30, zorder=10)
        ax.text(x, y, z+0.08, k, color="red", fontsize=11, weight="bold")
    ax.set_xlim(-2.4, 2.4); ax.set_ylim(-1.2, 1.2); ax.set_zlim(0, 1.6)
    ax.set_box_aspect((4.8, 2.4, 1.6)); ax.view_init(22, -55)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]")
    ax.set_title("Simplified half-car CAD (generated)  —  points G, F, R, H")
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "half_car_render.png"), dpi=150)
    print("triangles:", len(TRIS))
