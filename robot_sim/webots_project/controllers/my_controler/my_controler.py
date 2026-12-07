import math
import numpy as np
from controller import Supervisor
from kinematicTools import robot6DOF

L_0, L_1, L_2, L_3, L_4, L_5 = (120.925, 54.0, 93.255, 27.0, 103.225, 0.0)

X_MM = 100.0
Y_MM = 0.0
Z_MM = 100.0
ROLL_DEG = 180.0
PITCH_DEG = 0.0
YAW_DEG = 0.0
ELBOW_POS = "up"

MOTOR_VELOCITY = 0.5
HOME_TIME = 2.0
MOVE_TIME = 6.0

robot = robot6DOF(L_0, L_1, L_2, L_3, L_4, L_5)

supervisor = Supervisor()
timestep = int(supervisor.getBasicTimeStep())
robot_node = supervisor.getSelf()
robot_node.enableContactPointsTracking(timestep, True)

joints_name = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
engines = [supervisor.getDevice(name) for name in joints_name]
sensors = [supervisor.getDevice(f"{name}_sensor") for name in joints_name]

for engine, sensor in zip(engines, sensors):
    max_vel = engine.getMaxVelocity()
    engine.setVelocity(min(MOTOR_VELOCITY, max_vel) if max_vel > 0 else MOTOR_VELOCITY)
    if sensor is not None:
        sensor.enable(timestep)


def run_steps(seconds):
    collisions = 0
    steps = max(1, int(seconds * 1000 / timestep))
    for _ in range(steps):
        if supervisor.step(timestep) == -1:
            return None
        if len(robot_node.getContactPoints(True)) > 0:
            collisions += 1
    return collisions


def compute_targets():
    with np.errstate(invalid="ignore", divide="ignore"):
        phi_rad = robot.inverseKinematic(
            X_MM, Y_MM, Z_MM, ROLL_DEG, PITCH_DEG, YAW_DEG,
            elbow_pos=ELBOW_POS, show_angles=False
        )

    if np.any(np.isnan(phi_rad)) or np.any(np.isinf(phi_rad)):
        print("Pozycja poza zasiegiem kinematycznym (IK = NaN).")
        return None

    real_servo_clamped = robot.angleConvertToRealModel(phi_rad)
    webots_rad = []
    all_in_range = True

    print(f"Cel: X={X_MM} mm, Y={Y_MM} mm, Z={Z_MM} mm | R={ROLL_DEG}, P={PITCH_DEG}, Y={YAW_DEG} deg")
    print("-" * 95)

    for i in range(6):
        ik_deg = np.degrees(phi_rad[i])
        dh_offset = robot.limits_map["dh_zero"][i]
        direction = robot.limits_map["direction"][i]
        mech_offset = robot.limits_map["offset"][i]
        min_servo = robot.limits_map["min_angle"][i]
        max_servo = robot.limits_map["max_angle"][i]

        delta_phi = ((ik_deg - dh_offset + 180.0) % 360.0) - 180.0
        angle_deg = direction * delta_phi
        servo_deg = 180.0 + angle_deg + mech_offset

        if servo_deg < min_servo and servo_deg + 360.0 <= max_servo:
            angle_deg += 360.0
            servo_deg += 360.0
        elif servo_deg > max_servo and servo_deg - 360.0 >= min_servo:
            angle_deg -= 360.0
            servo_deg -= 360.0

        angle_rad = math.radians(angle_deg)
        urdf_min_deg = math.degrees(engines[i].getMinPosition())
        urdf_max_deg = math.degrees(engines[i].getMaxPosition())

        in_servo_limit = min_servo <= servo_deg <= max_servo
        in_urdf_limit = urdf_min_deg - 0.01 <= angle_deg <= urdf_max_deg + 0.01
        status = "OK" if (in_servo_limit and in_urdf_limit) else "POZA ZAKRESEM"
        if not (in_servo_limit and in_urdf_limit):
            all_in_range = False

        print(
            f"{joints_name[i]} | IK: {ik_deg:7.2f} deg | Serwo: {servo_deg:7.2f} deg "
            f"(clamped: {real_servo_clamped[i]:6.2f}) | Webots: {angle_deg:7.2f} deg | "
            f"URDF: [{urdf_min_deg:7.2f}, {urdf_max_deg:7.2f}] | {status}"
        )
        webots_rad.append(angle_rad)

    print("-" * 95)
    if not all_in_range:
        print("UWAGA: Co najmniej jeden staw przekracza limity!")
        return None
    return webots_rad


for engine in engines:
    engine.setPosition(0.0)
run_steps(HOME_TIME)

targets_rad = compute_targets()
if targets_rad is not None:
    for engine, rad in zip(engines, targets_rad):
        engine.setPosition(float(rad))
    col = run_steps(MOVE_TIME)
    print(f"Koniec ruchu. Liczba krokow z kolizja: {col}")
    print("Odczyt z sensorow Webots [deg]:")
    for name, sensor in zip(joints_name, sensors):
        if sensor is not None:
            print(f"  {name}: {math.degrees(sensor.getValue()):7.2f} deg")

while supervisor.step(timestep) != -1:
    pass