import csv
from collections import Counter
import numpy as np
import matplotlib.pyplot as plt

CSV_PATH = "workspace_results_2.csv"

point_counts = Counter()
total_time = None

with open(CSV_PATH, mode="r", encoding="utf-8") as f:
    reader = csv.reader(f)
    next(reader, None)
    for row in reader:
        if not row:
            continue
        if row[0] == "total_time_s":
            total_time = float(row[1])
            continue
        if len(row) < 3:
            continue
        x, y, z = float(row[0]), float(row[1]), float(row[2])
        point_counts[(x, y, z)] += 1

pts = np.array(list(point_counts.keys()))
counts = np.array(list(point_counts.values()))

xs, ys, zs = pts[:, 0], pts[:, 1], pts[:, 2]

print(f"Unikalne punkty (X,Y,Z): {len(pts)}")
print(f"Laczna liczba poz: {counts.sum()}")
print(f"X: {xs.min():.1f} .. {xs.max():.1f} mm")
print(f"Y: {ys.min():.1f} .. {ys.max():.1f} mm")
print(f"Z: {zs.min():.1f} .. {zs.max():.1f} mm")
if total_time is not None:
    print(f"Czas przeszukiwania: {total_time:.2f} s")

fig1 = plt.figure("Przestrzen robocza 3D", figsize=(8, 7))
ax3d = fig1.add_subplot(1, 1, 1, projection="3d")
sc1 = ax3d.scatter(xs, ys, zs, c=counts, cmap="viridis", s=18, alpha=0.8)
ax3d.scatter([0], [0], [0], c="red", s=80, marker="^", label="Baza (0,0,0)")
ax3d.set_title("Przestrzen robocza 3D")
ax3d.set_xlabel("X [mm]")
ax3d.set_ylabel("Y [mm]")
ax3d.set_zlabel("Z [mm]")
ax3d.legend()

max_range = np.array([xs.max() - xs.min(), ys.max() - ys.min(), zs.max() - zs.min()]).max() / 2.0
mid_x = (xs.max() + xs.min()) * 0.5
mid_y = (ys.max() + ys.min()) * 0.5
mid_z = (zs.max() + zs.min()) * 0.5
ax3d.set_xlim(mid_x - max_range, mid_x + max_range)
ax3d.set_ylim(mid_y - max_range, mid_y + max_range)
ax3d.set_zlim(mid_z - max_range, mid_z + max_range)

cbar1 = fig1.colorbar(sc1, ax=ax3d, pad=0.1, shrink=0.75)
cbar1.set_label("Liczba osiagalnych orientacji")
fig1.tight_layout()

fig2 = plt.figure("Rzut XY", figsize=(7, 7))
ax_xy = fig2.add_subplot(1, 1, 1)
sc2 = ax_xy.scatter(xs, ys, c=counts, cmap="viridis", s=18, alpha=0.8)
ax_xy.scatter([0], [0], c="red", s=80, marker="^")
ax_xy.set_title("Rzut XY (widok z gory)")
ax_xy.set_xlabel("X [mm]")
ax_xy.set_ylabel("Y [mm]")
ax_xy.set_aspect("equal", adjustable="box")
ax_xy.grid(True)
cbar2 = fig2.colorbar(sc2, ax=ax_xy)
cbar2.set_label("Liczba osiagalnych orientacji")
fig2.tight_layout()

fig3 = plt.figure("Rzut XZ", figsize=(7, 7))
ax_xz = fig3.add_subplot(1, 1, 1)
sc3 = ax_xz.scatter(xs, zs, c=counts, cmap="viridis", s=18, alpha=0.8)
ax_xz.scatter([0], [0], c="red", s=80, marker="^")
ax_xz.set_title("Rzut XZ (widok z boku)")
ax_xz.set_xlabel("X [mm]")
ax_xz.set_ylabel("Z [mm]")
ax_xz.set_aspect("equal", adjustable="box")
ax_xz.grid(True)
cbar3 = fig3.colorbar(sc3, ax=ax_xz)
cbar3.set_label("Liczba osiagalnych orientacji")
fig3.tight_layout()

fig4 = plt.figure("Rzut YZ", figsize=(7, 7))
ax_yz = fig4.add_subplot(1, 1, 1)
sc4 = ax_yz.scatter(ys, zs, c=counts, cmap="viridis", s=18, alpha=0.8)
ax_yz.scatter([0], [0], c="red", s=80, marker="^")
ax_yz.set_title("Rzut YZ (widok z przodu)")
ax_yz.set_xlabel("Y [mm]")
ax_yz.set_ylabel("Z [mm]")
ax_yz.set_aspect("equal", adjustable="box")
ax_yz.grid(True)
cbar4 = fig4.colorbar(sc4, ax=ax_yz)
cbar4.set_label("Liczba osiagalnych orientacji")
fig4.tight_layout()

plt.show()