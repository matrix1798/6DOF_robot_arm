import numpy as np
from ..tools.kinematicTools import robot6DOF
import code.tools.mathTools as mt

"""
Test S1 — Spójność numeryczna kinematyki (Python)

Cel:
    Weryfikacja zgodności kinematyki prostej (FK) i odwrotnej (IK) poprzez
    sprawdzenie złożenia FK(IK(P)) na:
      1. Zbiorze N = 100 losowych, osiągalnych punktów z różnymi orientacjami RPY.
      2. Przypadkach brzegowych:
         - konfiguracja łokieć w górę ('up') vs łokieć w dół ('down'),
         - osobliwość nadgarstka (phi_4 ≈ 0),
         - punkty bliskie granicy zasięgu (wyprostowanie łokcia).

Metryki zbierane do pracy:
    - błąd położenia e_FK/IK = ||p_FK - p_zad||_2 [mm] (średni, maksymalny, std),
    - błąd orientacji e_ori [deg] wyznaczony jako kąt obrotu macierzy błędu
      R_err = R_zad^T @ R_FK (odporny na zawijanie kątów RPY i gimbal lock).

Uruchomienie (z katalogu głównego projektu):
    python -m code.tests.test_s1
"""

# Parametry geometryczne robota z modelu CAD [mm]
L_0, L_1, L_2, L_3, L_4, L_5 = 120.925, 54.0, 93.255, 27.0, 103.225, 0.0

N_SAMPLES = 100
RANDOM_SEED = 42


def orientation_error_deg(rpy_target_deg, rpy_actual_deg):
    """
    Oblicza dokładny kątowy błąd orientacji [deg] między dwoma orientacjami RPY
    na podstawie śladu macierzy błędu R_err = R_zad^T @ R_FK:
        e_ori = arccos((tr(R_err) - 1) / 2)
    """
    R_target = mt.rotation_mat(*rpy_target_deg)
    R_actual = mt.rotation_mat(*rpy_actual_deg)
    R_err = R_target.T @ R_actual
    cos_angle = np.clip((np.trace(R_err) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.degrees(np.arccos(cos_angle)))


def evaluate_pose(robot: robot6DOF, pose, elbow_pos: str = "up"):
    """
    Dla zadanej pozy P = [X, Y, Z, roll, pitch, yaw] (mm, deg) oblicza:
        q_ik = IK(P)
        P_fk = FK(q_ik)
    i zwraca słownik z błędami położenia i orientacji.
    """
    x, y, z, r, p, yw = pose
    with np.errstate(invalid="ignore", divide="ignore"):
        q_ik = robot.inverseKinematic(
            x, y, z, r, p, yw, elbow_pos=elbow_pos, show_angles=False
        )

    if np.any(np.isnan(q_ik)) or np.any(np.isinf(q_ik)):
        return {
            "valid": False,
            "pos_err_mm": np.nan,
            "ori_err_deg": np.nan,
            "q_ik": q_ik,
            "pose_fk": None,
        }

    x_fk, y_fk, z_fk, r_fk, p_fk, yw_fk = robot.forwardKinematic(q_ik)
    rpy_fk_deg = [np.degrees(r_fk), np.degrees(p_fk), np.degrees(yw_fk)]

    if np.any(np.isnan([x_fk, y_fk, z_fk, *rpy_fk_deg])):
        return {
            "valid": False,
            "pos_err_mm": np.nan,
            "ori_err_deg": np.nan,
            "q_ik": q_ik,
            "pose_fk": [x_fk, y_fk, z_fk, *rpy_fk_deg],
        }

    pos_err_mm = float(
        np.linalg.norm(np.array([x_fk, y_fk, z_fk]) - np.array([x, y, z]))
    )
    ori_err_deg = orientation_error_deg([r, p, yw], rpy_fk_deg)

    return {
        "valid": True,
        "pos_err_mm": pos_err_mm,
        "ori_err_deg": ori_err_deg,
        "q_ik": q_ik,
        "pose_fk": [x_fk, y_fk, z_fk, *rpy_fk_deg],
    }


def generate_reachable_poses(robot: robot6DOF, n: int, seed: int = 42):
    """
    Generuje n gwarantowanie osiągalnych póz [X, Y, Z, roll, pitch, yaw] (mm, deg)
    poprzez wylosowanie kątów przegubów w dopuszczalnych zakresach z limits_map
    i wyznaczenie odpowiadającej im pozy przez FK.

    Odfiltrowywane są przypadki bliskie osobliwości gimbal lock (|pitch| > 85°)
    oraz osobliwości nadgarstka (|phi_4| < 2°), ponieważ są one testowane osobno.
    """
    rng = np.random.default_rng(seed)
    poses = []
    min_a = robot.limits_map["min_angle"]
    max_a = robot.limits_map["max_angle"]

    while len(poses) < n:
        # Losowanie kątów w zakresie serw [deg] i konwersja na model matematyczny [rad]
        servo_deg = [rng.uniform(min_a[i], max_a[i]) for i in range(6)]
        q_math = robot.angleConvertToMathModel(servo_deg)

        # Unikamy osobliwości nadgarstka w zbiorze ogólnym (jest testowana osobno)
        if abs(np.sin(q_math[4])) < np.sin(np.radians(2.0)):
            continue

        x, y, z, r, p, yw = robot.forwardKinematic(q_math)
        r_deg, p_deg, yw_deg = np.degrees(r), np.degrees(p), np.degrees(yw)

        if np.any(np.isnan([x, y, z, r_deg, p_deg, yw_deg])):
            continue
        # Unikamy osobliwości reprezentacji RPY (gimbal lock przy pitch = ±90°)
        if abs(p_deg) > 85.0:
            continue

        poses.append([float(x), float(y), float(z), float(r_deg), float(p_deg), float(yw_deg)])

    return poses


def summarize_results(label: str, results: list):
    valid = [r for r in results if r["valid"]]
    n_total = len(results)
    n_valid = len(valid)

    pos_errs = np.array([r["pos_err_mm"] for r in valid], dtype=float)
    ori_errs = np.array([r["ori_err_deg"] for r in valid], dtype=float)

    print(f"\n{'=' * 72}")
    print(f"{label}")
    print(f"{'=' * 72}")
    print(f"Poprawne rozwiązania : {n_valid} / {n_total}")

    if n_valid == 0:
        print("Brak poprawnych rozwiązań do podsumowania.")
        return

    print(
        f"Błąd położenia e_FK/IK [mm] : "
        f"średni = {pos_errs.mean():.3e}, "
        f"maks = {pos_errs.max():.3e}, "
        f"std = {pos_errs.std():.3e}"
    )
    print(
        f"Błąd orientacji e_ori [deg] : "
        f"średni = {ori_errs.mean():.3e}, "
        f"maks = {ori_errs.max():.3e}, "
        f"std = {ori_errs.std():.3e}"
    )


def run_wrist_singularity_tests(robot: robot6DOF):
    """
    Testuje osobliwość nadgarstka (phi_4 ≈ 0), czyli sytuację, gdy osie złączy
    phi_3 i phi_5 pokrywają się. W kinematicTools.py próg przełączenia wynosi
    sin(phi_4) < 1e-6.
    """
    print(f"\n{'=' * 72}")
    print("PRZYPADKI BRZEGOWE — Osobliwość nadgarstka (phi_4 ≈ 0)")
    print(f"{'=' * 72}")
    print(
        f"{'phi_4 [deg]':>14} | {'phi_3_zad':>9} | {'phi_5_zad':>9} | "
        f"{'e_FK/IK [mm]':>13} | {'e_ori [deg]':>13} | {'Status'}"
    )
    print("-" * 72)

    test_cases = [
        # (phi_4_deg, phi_3_deg, phi_5_deg)
        (0.0,      0.0,    0.0),
        (0.0,     35.0,   25.0),
        (0.0,    -60.0,  110.0),
        (1e-5,    30.0,  -45.0),   # poniżej progu sin_phi4 < 1e-6 (~5.7e-5 deg)
        (1e-4,    30.0,  -45.0),   # tuż powyżej progu sin_phi4 = 1e-6
        (1e-3,    30.0,  -45.0),
        (0.01,   -40.0,   70.0),
        (0.1,     80.0,  -20.0),
    ]

    results = []
    for phi4_deg, phi3_deg, phi5_deg in test_cases:
        q_test = np.radians([25.0, 65.0, -40.0, phi3_deg, phi4_deg, phi5_deg])
        x, y, z, r, p, yw = robot.forwardKinematic(q_test)
        pose = [x, y, z, np.degrees(r), np.degrees(p), np.degrees(yw)]
        res = evaluate_pose(robot, pose, elbow_pos="up")
        results.append(res)

        status = "OK" if res["valid"] else "BŁĄD (NaN)"
        print(
            f"{phi4_deg:14.6g} | {phi3_deg:9.2f} | {phi5_deg:9.2f} | "
            f"{res['pos_err_mm']:13.3e} | {res['ori_err_deg']:13.3e} | {status}"
        )

    valid = [r for r in results if r["valid"]]
    if valid:
        pos_errs = [r["pos_err_mm"] for r in valid]
        ori_errs = [r["ori_err_deg"] for r in valid]
        print("-" * 72)
        print(
            f"Podsumowanie (phi_4 ≈ 0): "
            f"e_FK/IK śr={np.mean(pos_errs):.3e} mm, maks={np.max(pos_errs):.3e} mm | "
            f"e_ori śr={np.mean(ori_errs):.3e} deg, maks={np.max(ori_errs):.3e} deg"
        )


def run_reach_boundary_tests(robot: robot6DOF):
    """
    Testuje punkty w pobliżu granicy zasięgu (wyprostowanie łokcia, |D| -> 1),
    gdzie wyrażenie sqrt(1 - D^2) w IK zbliża się do zera.
    """
    print(f"\n{'=' * 72}")
    print("PRZYPADKI BRZEGOWE — Blisko granicy zasięgu (wyprostowanie łokcia)")
    print(f"{'=' * 72}")
    print(
        f"{'phi_2 [deg]':>12} | {'Konfig.':>8} | "
        f"{'e_FK/IK [mm]':>13} | {'e_ori [deg]':>13} | {'Status'}"
    )
    print("-" * 72)

    # W przyjętej konwencji DH wyprostowanie łokcia odpowiada phi_2 = -90 deg (D = 1)
    # lub pełne złożenie phi_2 = +90 deg (D = -1).
    for phi2_deg in (-89.9, -89.0, -85.0, 85.0, 89.0):
        q_test = np.radians([20.0, 75.0, phi2_deg, 15.0, 30.0, -25.0])
        x, y, z, r, p, yw = robot.forwardKinematic(q_test)
        pose = [x, y, z, np.degrees(r), np.degrees(p), np.degrees(yw)]
        for elbow in ("up", "down"):
            res = evaluate_pose(robot, pose, elbow_pos=elbow)
            status = "OK" if res["valid"] else "BŁĄD (NaN)"
            print(
                f"{phi2_deg:12.2f} | {elbow:>8} | "
                f"{res['pos_err_mm']:13.3e} | {res['ori_err_deg']:13.3e} | {status}"
            )


def main():
    robot = robot6DOF(L_0, L_1, L_2, L_3, L_4, L_5)

    # 1. Zbiór N = 100 losowych, osiągalnych punktów z różnymi orientacjami RPY
    poses = generate_reachable_poses(robot, n=N_SAMPLES, seed=RANDOM_SEED)

    results_up = [evaluate_pose(robot, pose, elbow_pos="up") for pose in poses]
    results_down = [evaluate_pose(robot, pose, elbow_pos="down") for pose in poses]

    summarize_results(
        f"TEST S1 — Zbiór N={N_SAMPLES} osiągalnych punktów (elbow_pos='up')",
        results_up,
    )
    summarize_results(
        f"TEST S1 — Zbiór N={N_SAMPLES} osiągalnych punktów (elbow_pos='down')",
        results_down,
    )

    # Weryfikacja, że 'up' i 'down' to rzeczywiście różne konfiguracje przegubowe
    # realizujące tę samą pozę końcówki
    joint_diffs = [
        np.degrees(np.linalg.norm(np.array(r_up["q_ik"][:3]) - np.array(r_dn["q_ik"][:3])))
        for r_up, r_dn in zip(results_up, results_down)
        if r_up["valid"] and r_dn["valid"]
    ]
    if joint_diffs:
        print(
            f"\nRóżnica konfiguracji 'up' vs 'down' w stawach 1-3: "
            f"średnia = {np.mean(joint_diffs):.2f} deg, "
            f"min = {np.min(joint_diffs):.2f} deg, maks = {np.max(joint_diffs):.2f} deg"
        )

    # 2. Przypadki brzegowe
    run_wrist_singularity_tests(robot)
    run_reach_boundary_tests(robot)


if __name__ == "__main__":
    main()
