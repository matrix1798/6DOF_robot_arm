import argparse
import contextlib
import io
import os
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec

from ..tools.kinematicTools import robot6DOF

"""
Test S2 — Symulacja obu metod interpolacji (Python)

Cel:
    Porównanie przejazdu między tą samą parą punktów P_start -> P_goal
    dla dwóch zaimplementowanych metod interpolacji w modelu matematycznym robot6DOF:
      1. Interpolacja osiowa (PTP — Point-to-Point w przestrzeni złączy),
      2. Interpolacja liniowa (ruch prostoliniowy XYZ + SLERP/NLERP dla orientacji).

Wyniki zbierane do pracy:
    - wektorowy wykres PDF (symulacja_python.pdf -> fig:symulacja_python):
      porównanie toru 3D końcówki (łuk vs linia prosta) oraz przebiegów kątów phi_0 .. phi_5,
    - zestawienie liczbowe: długość toru 3D, maksymalne i średnie odchylenie
      od odcinka prostego dla obu metod.

Uruchomienie (z katalogu głównego projektu):
    python -m code.tests.test_s2
    python -m code.tests.test_s2 --no-show   (tylko zapis PDF bez otwierania okna)
"""

# Parametry geometryczne robota z modelu CAD [mm]
L_0, L_1, L_2, L_3, L_4, L_5 = 120.925, 54.0, 93.255, 27.0, 103.225, 0.0

# Para punktów testowych: [X, Y, Z [mm], roll, pitch, yaw [deg]]
P_START = [180.0,  110.0, 120.0, 0.0, 70.0,  20.0]
P_GOAL  = [180.0, -110.0, 170.0, 0.0, 70.0, -20.0]

N_STEPS = 100
MAX_V_RAD_S = 1.0  # [rad/s] maksymalna prędkość złącza dla axialInterpolation

OUTPUT_PDF = os.path.join(os.path.dirname(os.path.abspath(__file__)), "symulacja_python.pdf")


def compute_ptp_trajectory(robot: robot6DOF, p_start, p_goal, n_steps, max_v):
    """
    Wyznacza trajektorię osiową (PTP) z synchronizacją prędkości złączy
    z wykorzystaniem robot.axialInterpolation().

    Zwraca:
        q_matrix (6 x n_steps) [rad], speeds [rad/s], total_time [s]
    """
    q_start = np.array(robot.inverseKinematic(*p_start, show_angles=False), dtype=float)
    speeds, q_goal = robot.axialInterpolation(p_start, p_goal, n_steps, max_v)
    q_goal = np.array(q_goal, dtype=float)
    speeds = np.array(speeds, dtype=float)

    diff = q_goal - q_start
    total_time = float(np.max(np.abs(diff)) / max_v) if np.max(np.abs(diff)) >= 1e-3 else 0.0

    t_vec = np.linspace(0.0, total_time, n_steps)
    direction = np.sign(diff)

    q_matrix = np.zeros((6, n_steps), dtype=float)
    for i in range(6):
        q_matrix[i, :] = q_start[i] + direction[i] * speeds[i] * t_vec

    return q_matrix, speeds, total_time


def compute_linear_trajectory(robot: robot6DOF, p_start, p_goal, n_steps):
    """
    Wyznacza trajektorię liniową XYZ + SLERP/NLERP z wykorzystaniem
    robot.linearInterpolation() (z wyciszeniem wydruków pośrednich z IK).
    """
    with contextlib.redirect_stdout(io.StringIO()):
        q_matrix = robot.linearInterpolation(p_start, p_goal, n_steps)
    return np.asarray(q_matrix, dtype=float)


def trajectory_fk_xyz(robot: robot6DOF, q_matrix):
    """Oblicza współrzędne (X, Y, Z) efektora dla wszystkich kroków trajektorii."""
    pts = np.zeros((q_matrix.shape[1], 3), dtype=float)
    for k in range(q_matrix.shape[1]):
        x, y, z, _, _, _ = robot.forwardKinematic(q_matrix[:, k])
        pts[k] = [x, y, z]
    return pts


def compute_path_metrics(pts_xyz, p_start_xyz, p_goal_xyz):
    """
    Oblicza długość toru 3D oraz odchylenie (maksymalne i średnie)
    od idealnego odcinka prostego łączącego P_start i P_goal.
    """
    seg_diffs = np.diff(pts_xyz, axis=0)
    path_length = float(np.sum(np.linalg.norm(seg_diffs, axis=1)))

    line_vec = p_goal_xyz - p_start_xyz
    line_len = float(np.linalg.norm(line_vec))
    line_dir = line_vec / line_len

    rel = pts_xyz - p_start_xyz
    proj = np.outer(rel @ line_dir, line_dir)
    perp_dists = np.linalg.norm(rel - proj, axis=1)

    return {
        "path_length_mm": path_length,
        "straight_dist_mm": line_len,
        "max_dev_mm": float(np.max(perp_dists)),
        "mean_dev_mm": float(np.mean(perp_dists)),
    }


def plot_comparison(q_ptp, q_lin, xyz_ptp, xyz_lin, metrics_ptp, metrics_lin, output_pdf):
    """Tworzy publikacyjny wykres wektorowy (PDF): tor 3D efektora oraz kąty phi_0..phi_5."""
    plt.style.use("default")
    plt.rcParams.update({
        "font.size": 9.5,
        "axes.titlesize": 10.5,
        "axes.labelsize": 9.5,
        "legend.fontsize": 8.5,
        "pdf.fonttype": 42,  # osadzenie czcionek TrueType w PDF
    })

    fig = plt.figure(figsize=(14.2, 6.4), facecolor="white")
    gs = GridSpec(3, 3, figure=fig, width_ratios=[1.55, 1.0, 1.0], wspace=0.32, hspace=0.45)

    # =====================================================
    # Lewy panel: Tor 3D końcówki (łuk PTP vs linia prosta)
    # =====================================================
    ax3d = fig.add_subplot(gs[:, 0], projection="3d")
    ax3d.set_facecolor("white")

    ax3d.plot(
        xyz_ptp[:, 0], xyz_ptp[:, 1], xyz_ptp[:, 2],
        "--", color="#E66101", linewidth=2.6,
        label=f"Osiowa PTP (maks. odch. {metrics_ptp['max_dev_mm']:.1f} mm)",
        zorder=5,
    )
    ax3d.plot(
        xyz_lin[:, 0], xyz_lin[:, 1], xyz_lin[:, 2],
        "-", color="#1F77B4", linewidth=2.6,
        label=f"Liniowa SLERP (maks. odch. {metrics_lin['max_dev_mm']:.2e} mm)",
        zorder=6,
    )

    ax3d.scatter(
        [xyz_lin[0, 0]], [xyz_lin[0, 1]], [xyz_lin[0, 2]],
        color="#2E8B57", edgecolor="black", s=65, label="$P_{start}$", zorder=8,
    )
    ax3d.scatter(
        [xyz_lin[-1, 0]], [xyz_lin[-1, 1]], [xyz_lin[-1, 2]],
        color="#8B1E3F", edgecolor="black", marker="s", s=65, label="$P_{goal}$", zorder=8,
    )

    ax3d.text(xyz_lin[0, 0] + 6, xyz_lin[0, 1] + 6, xyz_lin[0, 2] - 8, "$P_{start}$", fontsize=9.5, fontweight="bold")
    ax3d.text(xyz_lin[-1, 0] + 6, xyz_lin[-1, 1] - 18, xyz_lin[-1, 2] + 6, "$P_{goal}$", fontsize=9.5, fontweight="bold")

    ax3d.set_title("Tor 3D efektora", pad=10)
    ax3d.set_xlabel("X [mm]", labelpad=6)
    ax3d.set_ylabel("Y [mm]", labelpad=6)
    ax3d.set_zlabel("Z [mm]", labelpad=6)

    # Równa skala osi 3D dopasowana do obu trajektorii
    all_pts = np.vstack([xyz_ptp, xyz_lin])
    mins = all_pts.min(axis=0)
    maxs = all_pts.max(axis=0)
    mid = 0.5 * (mins + maxs)
    half_range = 0.58 * float(np.max(maxs - mins))
    ax3d.set_xlim(mid[0] - half_range, mid[0] + half_range)
    ax3d.set_ylim(mid[1] - half_range, mid[1] + half_range)
    ax3d.set_zlim(mid[2] - half_range, mid[2] + half_range)
    ax3d.view_init(elev=22, azim=35)
    ax3d.legend(
        loc="upper center", bbox_to_anchor=(0.5, -0.04),
        ncol=2, framealpha=0.95, fontsize=8.2,
    )

    # =====================================================
    # Prawa strona: Przebiegi kątów złączy phi_0 .. phi_5
    # =====================================================
    s = np.linspace(0.0, 1.0, q_lin.shape[1])
    q_ptp_deg = np.degrees(q_ptp)
    q_lin_deg = np.degrees(q_lin)

    for idx in range(6):
        row = idx // 2
        col = 1 + (idx % 2)
        ax = fig.add_subplot(gs[row, col])

        ax.plot(s, q_ptp_deg[idx], "--", color="#E66101", linewidth=2.0, label="Osiowa (PTP)")
        ax.plot(s, q_lin_deg[idx], "-", color="#1F77B4", linewidth=2.0, label="Liniowa (SLERP)")

        ax.set_title(f"Złącze $\\varphi_{idx}$")
        ax.set_ylabel("Kąt [°]")
        if row == 2:
            ax.set_xlabel("Postęp ruchu $s$ [-]")
        ax.grid(True, linestyle=":", alpha=0.7)

        if idx == 0:
            ax.legend(loc="best", framealpha=0.9, fontsize=8.0)

    fig.savefig(output_pdf, format="pdf", bbox_inches="tight")
    print(f"\nZapisano wektorowy wykres PDF: {output_pdf}")
    return fig


def main():
    parser = argparse.ArgumentParser(description="Test S2 — Symulacja obu metod interpolacji")
    parser.add_argument("--no-show", action="store_true", help="Nie otwieraj okna Matplotlib (tylko zapis PDF)")
    args = parser.parse_args()

    robot = robot6DOF(L_0, L_1, L_2, L_3, L_4, L_5)

    # 1. Obliczenie obu trajektorii dla tej samej pary punktów P_start -> P_goal
    q_ptp, ptp_speeds, ptp_time = compute_ptp_trajectory(robot, P_START, P_GOAL, N_STEPS, MAX_V_RAD_S)
    q_lin = compute_linear_trajectory(robot, P_START, P_GOAL, N_STEPS)

    # 2. Sprawdzenie poprawności numerycznej (brak NaN)
    if np.isnan(q_ptp).any() or np.isnan(q_lin).any():
        raise RuntimeError("Trajektoria zawiera wartości NaN — punkt lub odcinek poza zasięgiem!")

    # 3. Wyznaczenie torów efektora w przestrzeni 3D (FK)
    xyz_ptp = trajectory_fk_xyz(robot, q_ptp)
    xyz_lin = trajectory_fk_xyz(robot, q_lin)

    p_start_xyz = np.array(P_START[:3], dtype=float)
    p_goal_xyz = np.array(P_GOAL[:3], dtype=float)

    metrics_ptp = compute_path_metrics(xyz_ptp, p_start_xyz, p_goal_xyz)
    metrics_lin = compute_path_metrics(xyz_lin, p_start_xyz, p_goal_xyz)

    # 4. Podsumowanie liczbowe w terminalu
    print("=" * 74)
    print("TEST S2 — Symulacja interpolacji osiowej (PTP) i liniowej (SLERP/NLERP)")
    print("=" * 74)
    print(f"P_start : X={P_START[0]:.1f}, Y={P_START[1]:.1f}, Z={P_START[2]:.1f} mm | "
          f"RPY=({P_START[3]:.1f}°, {P_START[4]:.1f}°, {P_START[5]:.1f}°)")
    print(f"P_goal  : X={P_GOAL[0]:.1f}, Y={P_GOAL[1]:.1f}, Z={P_GOAL[2]:.1f} mm | "
          f"RPY=({P_GOAL[3]:.1f}°, {P_GOAL[4]:.1f}°, {P_GOAL[5]:.1f}°)")
    print(f"Liczba kroków N = {N_STEPS}, max_v (PTP) = {MAX_V_RAD_S:.2f} rad/s, czas PTP = {ptp_time:.3f} s")
    print(f"Odległość euklidesowa ||P_goal - P_start|| = {metrics_lin['straight_dist_mm']:.3f} mm")
    print("-" * 74)
    print(
        f"Osiowa (PTP)    | długość toru = {metrics_ptp['path_length_mm']:7.3f} mm | "
        f"odchylenie: śr = {metrics_ptp['mean_dev_mm']:6.3f} mm, maks = {metrics_ptp['max_dev_mm']:6.3f} mm"
    )
    print(
        f"Liniowa (SLERP) | długość toru = {metrics_lin['path_length_mm']:7.3f} mm | "
        f"odchylenie: śr = {metrics_lin['mean_dev_mm']:.3e} mm, maks = {metrics_lin['max_dev_mm']:.3e} mm"
    )
    print("-" * 74)
    print("Zsynchronizowane prędkości złączy dla PTP [deg/s]:")
    for i, spd in enumerate(ptp_speeds):
        print(f"  phi_{i}: {np.degrees(spd):7.2f} deg/s ({spd:.4f} rad/s)")

    # 5. Wykres i eksport wektorowego PDF
    plot_comparison(q_ptp, q_lin, xyz_ptp, xyz_lin, metrics_ptp, metrics_lin, OUTPUT_PDF)

    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
