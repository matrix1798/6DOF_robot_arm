import flet as ft
import flet.canvas as cv
import csv
import os
from collections import deque
import time
import threading
import asyncio
import numpy as np
from .tools.kinematicTools import robot6DOF
from code.connection import servoConect

L_0, L_1, L_2, L_3, L_4, L_5 = 120.925, 54, 93.255, 27, 103.225, 0.0

limits_map = {
            'min_angle': [ 0.0,  80.6,  58.0,   0.0,  27.6,   0.0],
            'max_angle': [360.0, 287.2, 302.9, 360.0, 280, 360.0],
            'offset':    [ -2.0,   1.7,   -0.22, -41.45, -26.6,   0.0],
            'dh_zero':   [  0.0,  90.0, -90.0, 180.0,  0.0,    0.0],
            'direction': [   -1,     1,     1,     -1,   -1,     1]
            }

robot = robot6DOF(L_0, L_1, L_2, L_3, L_4, L_5, limits_map)

global_pos_X, global_pos_Y, global_pos_Z, global_pos_roll, global_pos_pitch, global_pos_yaw = [0.0 for _ in range(6)]

async def main(page: ft.Page):
    
    page.title = "6DOF robot menager"
    page.window.width = 1400
    page.window.height = 750
    # in new Flet a method window.center() is in asynchronus loop
    await page.window.center()
    page.bgcolor = ft.Colors.WHITE
    page.horizontal_alignment = ft.CrossAxisAlignment.CENTER
    page.vertical_alignment = ft.MainAxisAlignment.CENTER

    try:
        conn = servoConect()
    except Exception as e:
        print(f"Port inizialization error: {e}")
        return

    def parse_float(value):
        if value is None:
            raise ValueError
        s = str(value).strip().replace(",", ".")
        if not s:
            raise ValueError
        num = float(s)
        if not np.isfinite(num):
            raise ValueError
        return num

    def parse_int(value):
        if value is None:
            raise ValueError
        s = str(value).strip()
        if not s:
            raise ValueError
        return int(s)

    def sendMessage(e):
        reset_linear_target()
        positions = []
        new_target_angles = []
        for idx in range(6):
            val = servo_pos_set_baner[idx].value

            if not val or not str(val).strip():
                if not conn.has_feedback:
                    print("Brak feedbacku z ESP32")
                    return
                try:
                    current_pos = int(conn.pos_array[idx])
                except (ValueError, TypeError):
                    print(f"Nieprawidlowy feedback dla serwa {idx+1}")
                    return
                positions.append(current_pos)
                new_target_angles.append((current_pos / 4095.0) * 360.0)
                     
            else:
                try:
                    val_float = parse_float(val)
                except (ValueError, TypeError):
                    print(f"Nieprawidlowy kat dla serwa {idx+1}")
                    return
                # map value 0-360 to 0-4095
                val = int(round((val_float * 4095.0) / 360.0))
                val = max(0, min(4095, val))
                positions.append(val)
                new_target_angles.append(max(0.0, min(360.0, val_float)))

        try:
            speed = parse_int(speed_change_text.value)

            if speed < 0:
                speed = 0
            if speed > 4095:
                speed = 4095

        except (ValueError, TypeError):
            print("Nieprawidłowa prędkość")
            return

        try:
            conn.sendMessage(positions, speed)
        except Exception as err:
            print(f"Blad wysylania do sterownika: {err}")
            return
        for idx in range(6):
            servo_target_angles[idx] = new_target_angles[idx]
        
    #---------------------------
    # Set manual servos position
    #---------------------------

    servo_pos_set_baner = []
    for i in range(6):
        servo_pos_set_baner.append(ft.TextField(
            label= str(i+1),
            width=70,
            color=ft.Colors.BLACK,
            label_style=ft.TextStyle(color=ft.Colors.BLACK)
        ))

    btn_send_positions = ft.Button(
        content='Send',
        on_click= sendMessage
    )
    servo_pos_set_baner.append(btn_send_positions)

    servo_position_input_bar = ft.Row(
        controls=servo_pos_set_baner,
        spacing=10,
        alignment=ft.MainAxisAlignment.CENTER
    )

    effector_pos_X = ft.Text(value="X: 0.0", color=ft.Colors.BLACK)
    effector_pos_Y = ft.Text(value="Y: 0.0", color=ft.Colors.BLACK)
    effector_pos_Z = ft.Text(value="Z: 0.0", color=ft.Colors.BLACK)
    effector_pos_p = ft.Text(value="pitch: 0.0", color=ft.Colors.BLACK)
    effector_pos_r = ft.Text(value="roll: 0.0", color=ft.Colors.BLACK)
    effector_pos_y = ft.Text(value="yaw: 0.0", color=ft.Colors.BLACK)

    effector_pos_panel = ft.Container(
        content=ft.Row(
            controls=[
                ft.Column(
                    controls=[effector_pos_X, effector_pos_Y, effector_pos_Z],
                    spacing=2,
                    alignment=ft.MainAxisAlignment.CENTER,
                    horizontal_alignment=ft.CrossAxisAlignment.START
                ),
                ft.Column(
                    controls=[ effector_pos_r, effector_pos_p, effector_pos_y],
                    spacing=2,
                    alignment=ft.MainAxisAlignment.CENTER,
                    horizontal_alignment=ft.CrossAxisAlignment.START
                )
            ],
            spacing=15,
            alignment=ft.MainAxisAlignment.CENTER,
            vertical_alignment=ft.CrossAxisAlignment.CENTER
        ),
        border=ft.Border.all(1, "#172033"),
        padding=10,
        alignment=ft.Alignment.CENTER
    )

    cont_servo_position = ft.Container(
        content=ft.Row(
            controls=[
                servo_position_input_bar,
                effector_pos_panel
            ],
            spacing=30,
            alignment=ft.MainAxisAlignment.CENTER,
            vertical_alignment=ft.CrossAxisAlignment.CENTER
        ),
        width=1340,
        height=90,
        border=ft.Border.all(1, "#172033"),
        alignment=ft.Alignment.CENTER
    )

    #--------------------------------------------
    # Show feedback data from servo bus controler
    #--------------------------------------------

    temp_text = []
    pos_text = []
    voltage_text = []
    current_text = []
    move_text = []
    load_text = []
    speed_text = []

    servo_feadback_rows = []
    for idx in range(6):
        name = ft.Text(value=f"Servo {idx+1}", color = ft.Colors.BLACK)
        temp = ft.Text(value="", color = ft.Colors.BLACK)
        pos = ft.Text(value=f"{conn.pos_array[idx]}", color = ft.Colors.BLACK)
        voltage = ft.Text(value="", color = ft.Colors.BLACK)
        current = ft.Text(value="", color = ft.Colors.BLACK)
        move = ft.Text(value="", color = ft.Colors.BLACK)
        load = ft.Text(value="", color = ft.Colors.BLACK)
        speed = ft.Text(value="", color = ft.Colors.BLACK)

        pos_text.append(pos)
        temp_text.append(temp)
        voltage_text.append(voltage)
        current_text.append(current)
        move_text.append(move)
        load_text.append(load)
        speed_text.append(speed)

        servo_feadback_rows.append(
            ft.DataRow(
                cells=[
                    ft.DataCell(name),
                    ft.DataCell(temp),
                    ft.DataCell(pos),
                    ft.DataCell(voltage),
                    ft.DataCell(current),
                    ft.DataCell(move),
                    ft.DataCell(load),
                    ft.DataCell(speed),
                ]
            )
        )

    servo_feadback_baner = ft.DataTable(
        columns=[
            ft.DataColumn(label=ft.Text("ID", color=ft.Colors.BLACK)),
            ft.DataColumn(label=ft.Text("Temp", color=ft.Colors.BLACK)),
            ft.DataColumn(label=ft.Text("Pos", color=ft.Colors.BLACK)),
            ft.DataColumn(label=ft.Text("Volt", color=ft.Colors.BLACK)),
            ft.DataColumn(label=ft.Text("Current", color=ft.Colors.BLACK)),
            ft.DataColumn(label=ft.Text("Move", color=ft.Colors.BLACK)),
            ft.DataColumn(label=ft.Text("Load", color=ft.Colors.BLACK)),
            ft.DataColumn(label=ft.Text("Speed", color=ft.Colors.BLACK)),
        ],
        rows=servo_feadback_rows,
        heading_row_height=30,
        data_row_min_height=30,
        data_row_max_height=30,
        column_spacing=24,
        horizontal_margin=12,
        vertical_lines=ft.BorderSide(1, "#172033"),
        horizontal_lines=ft.BorderSide(1, "#172033"),
    )

    cont_feedback_baner = ft.Container(
        content=servo_feadback_baner,
        width=720,
        height=250,
        border=ft.Border.all(1, "#172033"),
        alignment=ft.Alignment.CENTER,
        padding=10
    )

    #------------------------------
    # Button to change servos speed
    #------------------------------

    speed_change_text = ft.TextField(
        label = 'Predkosc:',
        value = '200',
        width = 160,
        color = ft.Colors.BLACK,
        label_style = ft.TextStyle(color=ft.Colors.BLACK)
    )

    #-----------------------
    # Invers kinematic baner
    #-----------------------

    ik_error_text = ft.Text(value="", color=ft.Colors.RED, size=12)

    def sendIK(e):
            positions = []

            try:
                X = parse_float(text_X_pos.value)
                Y = parse_float(text_Y_pos.value)
                Z = parse_float(text_Z_pos.value)
                roll = parse_float(text_roll_pos.value)
                pitch = parse_float(text_pitch_pos.value)
                yaw = parse_float(text_yaw_pos.value)

                speed = parse_int(speed_change_text.value)
                if speed < 0: speed = 0
                if speed > 4095: speed = 4095

            except (ValueError, TypeError):
                ik_error_text.value = "Nieprawidlowy format danych w IK"
                page.update()
                return

            try:
                with np.errstate(invalid="ignore", divide="ignore"):
                    angles = robot.inverseKinematic(X, Y, Z, roll, pitch, yaw, elbow_pos='up', show_angles=False)
            except Exception:
                ik_error_text.value = "Blad obliczen IK"
                page.update()
                return

            if angles is None or np.isnan(angles).any() or np.isinf(angles).any():
                ik_error_text.value = "Pozycja poza zasiegiem w IK"
                page.update()
                return

            angles_conv = robot.angleConvertToRealModel(angles)
            
            for idx in range(6):
                val_deg = angles_conv[idx]
                val_mapped = max(0, min(4095, int(round((val_deg * 4095.0) / 360.0))))
                positions.append(val_mapped)
            
            try:
                conn.sendMessage(positions, speed)
            except Exception as err:
                ik_error_text.value = f"Blad wysylania: {err}"
                page.update()
                return

            ik_error_text.value = ""
            for idx in range(6):
                servo_target_angles[idx] = float(angles_conv[idx])
            set_linear_target([X, Y, Z, roll, pitch, yaw])
            page.update()

    def checkIK(e):
            try:
                X = parse_float(text_X_pos.value)
                Y = parse_float(text_Y_pos.value)
                Z = parse_float(text_Z_pos.value)
                roll = parse_float(text_roll_pos.value)
                pitch = parse_float(text_pitch_pos.value)
                yaw = parse_float(text_yaw_pos.value)
            except (ValueError, TypeError):
                ik_error_text.value = "Nieprawidlowy format danych w IK"
                for txt in compute_servo_pos_list:
                    txt.value = ""
                page.update()
                return

            try:
                with np.errstate(invalid="ignore", divide="ignore"):
                    angles = robot.inverseKinematic(X, Y, Z, roll, pitch, yaw, elbow_pos='up', show_angles=False)
            except Exception:
                ik_error_text.value = "Blad obliczen IK"
                for txt in compute_servo_pos_list:
                    txt.value = ""
                page.update()
                return

            if angles is None or np.isnan(angles).any() or np.isinf(angles).any():
                ik_error_text.value = "Pozycja poza zasiegiem w IK"
                for txt in compute_servo_pos_list:
                    txt.value = ""
                page.update()
                return

            angles_conv = robot.angleConvertToRealModel(angles)
            ik_error_text.value = ""

            for i, angle in enumerate(angles_conv):
                compute_servo_pos_list[i].value = f"Servo {i+1}: {angle:.2f}"
            page.update()

    text_X_pos = ft.TextField(label = 'X', width = 70, color = ft.Colors.BLACK, label_style = ft.TextStyle(color=ft.Colors.BLACK))
    text_Y_pos = ft.TextField(label = 'Y', width = 70, color = ft.Colors.BLACK, label_style = ft.TextStyle(color=ft.Colors.BLACK))
    text_Z_pos = ft.TextField(label = 'Z', width = 70, color = ft.Colors.BLACK, label_style = ft.TextStyle(color=ft.Colors.BLACK))
    text_roll_pos = ft.TextField(label = 'roll', width = 70, color = ft.Colors.BLACK, label_style = ft.TextStyle(color=ft.Colors.BLACK))
    text_pitch_pos = ft.TextField(label = 'pitch', width = 70, color = ft.Colors.BLACK, label_style = ft.TextStyle(color=ft.Colors.BLACK))
    text_yaw_pos = ft.TextField(label = 'yaw', width = 70, color = ft.Colors.BLACK, label_style = ft.TextStyle(color=ft.Colors.BLACK))
    btn_IK = ft.Button(content = 'Send', on_click = sendIK)
    btn_check_IK = ft.Button(content='Check', on_click= checkIK)

    compute_servo_pos_list = []
    for _ in range(6):
        compute_servo_pos_list.append(ft.Text(value='', color=ft.Colors.BLACK))

    IK_baner_column = ft.Row(
        controls = [
            ft.Column(
                controls = [text_X_pos, text_Y_pos,text_Z_pos],
                alignment= ft.MainAxisAlignment.CENTER,
                horizontal_alignment= ft.CrossAxisAlignment.CENTER,
                spacing=10
                ),
            ft.Column(
                controls = [text_roll_pos,text_pitch_pos,text_yaw_pos],
                alignment= ft.MainAxisAlignment.CENTER,
                horizontal_alignment= ft.CrossAxisAlignment.CENTER,
                spacing=10                
                ),
            btn_IK,
            btn_check_IK,
            ft.Column(
                controls=compute_servo_pos_list,
                alignment= ft.MainAxisAlignment.CENTER,
                horizontal_alignment= ft.CrossAxisAlignment.CENTER,
                spacing=10  
            )
        ],
        spacing = 20,
        alignment=ft.MainAxisAlignment.CENTER,
        vertical_alignment=ft.CrossAxisAlignment.CENTER
    ) 

    cont_IK_baner = ft.Container(
        content=ft.Column(
            controls=[
                IK_baner_column,
                ik_error_text
            ],
            alignment=ft.MainAxisAlignment.CENTER,
            horizontal_alignment=ft.CrossAxisAlignment.CENTER,
            spacing=6
        ),
        width = 600,
        height = 250,
        border = ft.Border.all(1,"#172033"),
        alignment = ft.Alignment.CENTER,
        )

    #---------------------------------
    # Linear intepolation cotrol panel
    #---------------------------------

    def double_button(axis, on_plus=None, on_minus=None, on_release=None):

        def plus_click(e):
            if on_plus:
                return on_plus(e)
            else:
                print(f"{axis}: +")

        def minus_click(e):
            if on_minus:
                return on_minus(e)
            else:
                print(f"{axis}: -")

        def make_hold_button(symbol, action):
            state = {"holding": False, "task_id": 0}

            async def hold_loop(task_id, e):
                res = action(e)
                if asyncio.iscoroutine(res):
                    await res
                if not (state["holding"] and state["task_id"] == task_id):
                    return
                await asyncio.sleep(0.35)
                while state["holding"] and state["task_id"] == task_id:
                    res = action(e)
                    if asyncio.iscoroutine(res):
                        await res
                    await asyncio.sleep(0.05)

            def on_down(e):
                state["holding"] = True
                state["task_id"] += 1
                page.run_task(hold_loop, state["task_id"], e)

            def on_stop(e):
                if state["holding"]:
                    state["holding"] = False
                    if on_release:
                        on_release(e)

            return ft.GestureDetector(
                mouse_cursor=ft.MouseCursor.CLICK,
                on_tap_down=on_down,
                on_tap_up=on_stop,
                on_tap_cancel=on_stop,
                on_exit=on_stop,
                content=ft.Container(
                    content=ft.Text(symbol, color="#172033", size=16),
                    width=63,
                    height=42,
                    bgcolor="#E8EDF5",
                    border=ft.Border.all(1, "#172033"),
                    border_radius=8,
                    alignment=ft.Alignment.CENTER,
                ),
            )

        return ft.Column(
            controls=[
                ft.Text(axis, color="#172033"),

                ft.Container(
                    width=65,
                    content=ft.Column(
                        controls=[
                            make_hold_button("+", plus_click),
                            make_hold_button("−", minus_click),
                        ],
                        spacing=2,
                        tight=True,
                    ),
                ),
            ],
            spacing=5,
            horizontal_alignment= ft.CrossAxisAlignment.CENTER,
            tight=True
        )

    global_pos_baner = [
        ft.Text(value=f"{global_pos_X}", color = ft.Colors.BLACK, width=65, text_align=ft.TextAlign.CENTER),
        ft.Text(value=f"{global_pos_Y}", color = ft.Colors.BLACK, width=65, text_align=ft.TextAlign.CENTER),
        ft.Text(value=f"{global_pos_Z}", color = ft.Colors.BLACK, width=65, text_align=ft.TextAlign.CENTER),
        ft.Text(value=f"{global_pos_roll}", color = ft.Colors.BLACK, width=65, text_align=ft.TextAlign.CENTER),
        ft.Text(value=f"{global_pos_pitch}", color = ft.Colors.BLACK, width=65, text_align=ft.TextAlign.CENTER),
        ft.Text(value=f"{global_pos_yaw}", color = ft.Colors.BLACK, width=65, text_align=ft.TextAlign.CENTER)
    ]


    step_pos_text = ft.TextField(
        label = 'Krok [mm]:',
        value = '5.0',
        width = 68,
        color = ft.Colors.BLACK,
        label_style = ft.TextStyle(color=ft.Colors.BLACK)
    )

    step_ang_text = ft.TextField(
        label = 'Krok [°]:',
        value = '5.0',
        width = 68,
        color = ft.Colors.BLACK,
        label_style = ft.TextStyle(color=ft.Colors.BLACK)
    )

    linear_steps_text = ft.TextField(
        label = 'Kroki:',
        value = '10',
        width = 68,
        color = ft.Colors.BLACK,
        label_style = ft.TextStyle(color=ft.Colors.BLACK)
    )

    linear_delay_text = ft.TextField(
        label = 'Czas [ms]:',
        value = '30',
        width = 68,
        color = ft.Colors.BLACK,
        label_style = ft.TextStyle(color=ft.Colors.BLACK)
    )

    linear_error_text = ft.Text(
        value = "",
        color = ft.Colors.RED,
        size = 12
    )

    linear_target_pos = None
    linear_lock = asyncio.Lock()

    def set_linear_target(pos):
        nonlocal linear_target_pos
        linear_target_pos = list(pos)
        for i in range(6):
            global_pos_baner[i].value = f"{linear_target_pos[i]:.2f}"

    def reset_linear_target():
        nonlocal linear_target_pos
        linear_target_pos = None
        for i in range(6):
            global_pos_baner[i].value = "-"

    async def move_linear(idx, direction):
        nonlocal linear_target_pos

        async with linear_lock:
            if idx < 3:
                try:
                    step = parse_float(step_pos_text.value)
                except (ValueError, TypeError):
                    linear_error_text.value = "Nieprawidlowy krok pozycji"
                    page.update()
                    return
            else:
                try:
                    step = parse_float(step_ang_text.value)
                except (ValueError, TypeError):
                    linear_error_text.value = "Nieprawidlowy krok kata"
                    page.update()
                    return

            if linear_target_pos is None:
                if not conn.has_feedback:
                    linear_error_text.value = "Brak feedbacku z ESP32"
                    page.update()
                    return
                try:
                    angles = np.zeros(6)
                    for j in range(6):
                        angles[j] = (int(conn.pos_array[j]) / 4095.0) * 360.0
                    angles_converted = robot.angleConvertToMathModel(angles)
                    with np.errstate(invalid="ignore", divide="ignore"):
                        X, Y, Z, roll, pitch, yaw = robot.forwardKinematic(angles_converted)
                    P_start = [X, Y, Z, np.degrees(roll), np.degrees(pitch), np.degrees(yaw)]
                    if np.isnan(P_start).any() or np.isinf(P_start).any():
                        raise ValueError
                except Exception:
                    linear_error_text.value = "Blad odczytu pozycji startowej"
                    page.update()
                    return
            else:
                P_start = list(linear_target_pos)

            P_goal = list(P_start)
            P_goal[idx] += direction * step

            try:
                accuracy = parse_int(linear_steps_text.value)
                if accuracy < 2:
                    accuracy = 2
            except (ValueError, TypeError):
                accuracy = 10

            try:
                delay_s = parse_float(linear_delay_text.value) / 1000.0
                if delay_s < 0:
                    delay_s = 0.0
            except (ValueError, TypeError):
                delay_s = 0.03

            try:
                with np.errstate(invalid="ignore", divide="ignore"):
                    q_matrix = robot.linearInterpolation(P_start, P_goal, accuracy)
            except Exception:
                linear_error_text.value = "Nie mozna wykonac ruchu"
                page.update()
                return

            if q_matrix is None or np.isnan(q_matrix).any() or np.isinf(q_matrix).any():
                linear_error_text.value = "Nie mozna wykonac ruchu (poza zasiegiem)"
                page.update()
                return

            linear_error_text.value = ""
            set_linear_target(P_goal)
            page.update()

            try:
                speed = parse_int(speed_change_text.value)
                if speed < 0: speed = 0
                if speed > 4095: speed = 4095
            except (ValueError, TypeError):
                speed = 200

            for i in range(1, q_matrix.shape[1]):
                angles_conv = robot.angleConvertToRealModel(q_matrix[:, i])
                positions = [max(0, min(4095, int(round((val_deg * 4095.0) / 360.0)))) for val_deg in angles_conv]
                try:
                    conn.sendMessage(positions, speed)
                except Exception as err:
                    linear_error_text.value = f"Blad wysylania: {err}"
                    page.update()
                    return
                for j in range(6):
                    servo_target_angles[j] = float(angles_conv[j])
                await asyncio.sleep(delay_s)

    axis = ["X","Y","Z","roll","pitch","yaw",]

    cont_control_panel = ft.Container(
        content=ft.Row(
            controls=[
                ft.Column(
                    controls=[
                        ft.Row(controls= [double_button(axi, on_plus=lambda e, i=idx: move_linear(i, 1), on_minus=lambda e, i=idx: move_linear(i, -1)) for idx, axi in enumerate(axis)], spacing=10, alignment=ft.MainAxisAlignment.CENTER),
                        ft.Row(controls= global_pos_baner, spacing=10, alignment=ft.MainAxisAlignment.CENTER),
                        linear_error_text
                    ],
                    alignment=ft.MainAxisAlignment.CENTER,
                    horizontal_alignment=ft.CrossAxisAlignment.CENTER,
                    spacing=6
                ),
                ft.Column(
                    controls=[
                        ft.Row(
                            controls=[step_pos_text, step_ang_text],
                            spacing=6,
                            alignment=ft.MainAxisAlignment.CENTER
                        ),
                        ft.Row(
                            controls=[linear_steps_text, linear_delay_text],
                            spacing=6,
                            alignment=ft.MainAxisAlignment.CENTER
                        )
                    ],
                    alignment=ft.MainAxisAlignment.CENTER,
                    horizontal_alignment=ft.CrossAxisAlignment.CENTER,
                    spacing=10
                )
            ],
            alignment=ft.MainAxisAlignment.CENTER,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
            spacing=8
        ),
        width = 600,
        height = 200,
        border = ft.Border.all(1,"#172033"),
        alignment= ft.Alignment.CENTER
    )

    #---------------------------------
    # Each joint cotrol panel
    #---------------------------------
    
    step_servo_text = ft.TextField(
        label = 'Krok:',
        value = '0.1',
        width = 70,
        color = ft.Colors.BLACK,
        label_style = ft.TextStyle(color=ft.Colors.BLACK)
    )

    servo_target_angles = [None] * 6

    def move_servo(idx, direction):
        reset_linear_target()
        try:
            step = parse_float(step_servo_text.value)
        except (ValueError, TypeError):
            step = 0.1

        for j in range(6):
            if servo_target_angles[j] is None:
                if not conn.has_feedback:
                    print("Brak feedbacku z ESP32")
                    return
                try:
                    servo_target_angles[j] = (int(conn.pos_array[j]) / 4095.0) * 360.0
                except (ValueError, TypeError):
                    return

        new_angle = servo_target_angles[idx] + direction * step

        min_ang = robot.limits_map['min_angle'][idx]
        max_ang = robot.limits_map['max_angle'][idx]
        new_angle = max(min_ang, min(max_ang, new_angle))
        servo_target_angles[idx] = new_angle

        positions = [
            max(0, min(4095, int(round((servo_target_angles[j] * 4095.0) / 360.0))))
            for j in range(6)
        ]

        try:
            speed = parse_int(speed_change_text.value)
            if speed < 0: speed = 0
            if speed > 4095: speed = 4095
        except (ValueError, TypeError):
            speed = 200

        try:
            conn.sendMessage(positions, speed)
        except Exception as err:
            print(f"Blad wysylania do sterownika: {err}")

    servo_axis = [f"Joint {i+1}" for i in range(6)]

    global_servo_baner = [
        ft.Text(value=f"{conn.pos_array[i]}", color = ft.Colors.BLACK, width=65, text_align=ft.TextAlign.CENTER) for i in range(6)
    ]

    cont_servo_control_panel = ft.Container(
        content=ft.Row(
            controls=[
                ft.Column(
                    controls=[
                        ft.Row(controls= [double_button(axi, on_plus=lambda e, i=idx: move_servo(i, 1), on_minus=lambda e, i=idx: move_servo(i, -1)) for idx, axi in enumerate(servo_axis)], spacing=10, alignment=ft.MainAxisAlignment.CENTER),
                        ft.Row(controls= global_servo_baner, spacing=10, alignment=ft.MainAxisAlignment.CENTER)
                    ],
                    alignment=ft.MainAxisAlignment.CENTER,
                    horizontal_alignment=ft.CrossAxisAlignment.CENTER,
                    spacing=10
                ),
                step_servo_text
            ],
            alignment=ft.MainAxisAlignment.CENTER,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
            spacing=10
        ),
        width = 540,
        height = 200,
        border = ft.Border.all(1,"#172033"),
        alignment= ft.Alignment.CENTER
    )

    #--------------------
    # turn off app button
    #--------------------

    async def closeApp(e):
        await page.window.destroy()

    close_app_btn = ft.Button(
        content = "Zamknij program.",
        icon = ft.Icons.CLOSE,
        icon_color = ft.Colors.RED,
        on_click = closeApp,
        width = 160
    )

    bottom_left_panel = ft.Container(
        content=ft.Row(
            controls=[
                ft.Column(
                    controls=[
                        speed_change_text,
                        close_app_btn
                    ],
                    alignment=ft.MainAxisAlignment.CENTER,
                    horizontal_alignment=ft.CrossAxisAlignment.CENTER,
                    spacing=20
                ),
                cont_servo_control_panel
            ],
            alignment=ft.MainAxisAlignment.CENTER,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
            spacing=20
        ),
        width=720,
        height=200,
        alignment=ft.Alignment.CENTER
    )

    #------------
    # Main widget
    #------------

    main_widget = ft.Column(
        controls=[
            cont_servo_position,
            ft.Row(
                controls=[cont_feedback_baner, cont_IK_baner],
                spacing=20,
                alignment=ft.MainAxisAlignment.CENTER
            ),
            ft.Row(
                controls=[bottom_left_panel, cont_control_panel],
                spacing=20,
                alignment=ft.MainAxisAlignment.CENTER
            )
        ],
        alignment=ft.MainAxisAlignment.CENTER,
        horizontal_alignment=ft.CrossAxisAlignment.CENTER,
        spacing=20
    )

    metrics_config = {
        "pos": ("Pozycja [°]", "°", ".2f"),
        "temp": ("Temperatura [°C]", "°C", ".0f"),
        "volt": ("Napiecie [V]", "V", ".1f"),
        "current": ("Prad [A]", "A", ".3f"),
        "move": ("Ruch", "", ".0f"),
        "load": ("Obciazenie [%]", "%", ".1f"),
        "speed": ("Predkosc [st/s]", "st/s", ".0f"),
    }

    chart_lock = threading.Lock()
    chart_history = {key: [deque(maxlen=100) for _ in range(6)] for key in metrics_config}
    is_recording = False
    record_start_time = 0.0
    recorded_rows = []
    measure_index = 1

    def on_feedback_received():
        nonlocal is_recording, record_start_time

        try:
            row_values = []
            per_metric = {k: [] for k in metrics_config}

            for i in range(6):
                pos_val = (int(conn.pos_array[i]) / 4095.0) * 360.0
                temp_val = float(int(conn.temp_array[i]))
                volt_val = int(conn.voltage_array[i]) * 0.1
                curr_val = int(conn.current_array[i]) * 0.0065
                move_val = float(int(conn.move_array[i]))
                load_val = int(conn.load_array[i]) * 0.1
                speed_val = float(int(conn.speed_array[i]))

                per_metric["pos"].append(pos_val)
                per_metric["temp"].append(temp_val)
                per_metric["volt"].append(volt_val)
                per_metric["current"].append(curr_val)
                per_metric["move"].append(move_val)
                per_metric["load"].append(load_val)
                per_metric["speed"].append(speed_val)

                row_values.extend([
                    round(pos_val, 3),
                    int(temp_val),
                    round(volt_val, 2),
                    round(curr_val, 4),
                    int(move_val),
                    round(load_val, 2),
                    int(speed_val),
                ])

            with chart_lock:
                for key, vals in per_metric.items():
                    for i in range(6):
                        chart_history[key][i].append(vals[i])

                if is_recording:
                    elapsed = round(time.perf_counter() - record_start_time, 4)
                    recorded_rows.append([elapsed] + row_values)
        except Exception as e:
            print(f"Feedback processing error: {e}")

    chart_w = 630
    chart_h = 165

    def build_chart_shapes(values, title, unit, fmt):
        pad_left = 55
        pad_right = 15
        pad_top = 24
        pad_bottom = 14
        plot_w = chart_w - pad_left - pad_right
        plot_h = chart_h - pad_top - pad_bottom

        shapes = [
            cv.Rect(0, 0, chart_w, chart_h, paint=ft.Paint(color=ft.Colors.WHITE, style=ft.PaintingStyle.FILL)),
        ]

        if values:
            y_min = min(values)
            y_max = max(values)
            if y_max - y_min < 1e-6:
                y_min -= 1.0
                y_max += 1.0
            else:
                margin = (y_max - y_min) * 0.1
                y_min -= margin
                y_max += margin
            latest_val = f"{values[-1]:{fmt}} {unit}".strip()
        else:
            y_min = 0.0
            y_max = 1.0
            latest_val = "-"

        y_mid = (y_min + y_max) / 2.0

        shapes.append(
            cv.Text(
                pad_left,
                4,
                f"{title}: {latest_val}",
                style=ft.TextStyle(color="#172033", size=12, weight=ft.FontWeight.BOLD),
            )
        )

        grid_paint = ft.Paint(color="#DCE3EE", stroke_width=1)
        for frac, label_val in ((0.0, y_max), (0.5, y_mid), (1.0, y_min)):
            y_px = pad_top + frac * plot_h
            shapes.append(cv.Line(pad_left, y_px, pad_left + plot_w, y_px, paint=grid_paint))
            shapes.append(
                cv.Text(
                    4,
                    y_px - 6,
                    f"{label_val:{fmt}}",
                    style=ft.TextStyle(color="#172033", size=10),
                )
            )

        shapes.append(
            cv.Rect(
                pad_left,
                pad_top,
                plot_w,
                plot_h,
                paint=ft.Paint(color="#172033", stroke_width=1, style=ft.PaintingStyle.STROKE),
            )
        )

        n = len(values)
        if n >= 2:
            path_elements = []
            for idx_pt, val in enumerate(values):
                x_px = pad_left + (idx_pt / (n - 1)) * plot_w
                y_px = pad_top + (1.0 - (val - y_min) / (y_max - y_min)) * plot_h
                if idx_pt == 0:
                    path_elements.append(cv.Path.MoveTo(x_px, y_px))
                else:
                    path_elements.append(cv.Path.LineTo(x_px, y_px))
            shapes.append(
                cv.Path(
                    path_elements,
                    paint=ft.Paint(color="#1E64C8", stroke_width=2, style=ft.PaintingStyle.STROKE),
                )
            )
        elif n == 1:
            x_px = pad_left + plot_w
            y_px = pad_top + (1.0 - (values[0] - y_min) / (y_max - y_min)) * plot_h
            shapes.append(
                cv.Circle(x_px, y_px, 3, paint=ft.Paint(color="#1E64C8", style=ft.PaintingStyle.FILL))
            )

        return shapes

    chart_canvases = [cv.Canvas(width=chart_w, height=chart_h) for _ in range(6)]

    def refresh_charts():
        metric_key = metric_dropdown.value
        _, unit, fmt = metrics_config[metric_key]
        with chart_lock:
            snapshots = [list(chart_history[metric_key][i]) for i in range(6)]
        for i in range(6):
            chart_canvases[i].shapes = build_chart_shapes(snapshots[i], f"Servo {i+1}", unit, fmt)

    def on_metric_select(e):
        refresh_charts()
        page.update()

    metric_dropdown = ft.Dropdown(
        label="Wielkosc",
        value="pos",
        width=220,
        color=ft.Colors.BLACK,
        label_style=ft.TextStyle(color=ft.Colors.BLACK),
        options=[ft.dropdown.Option(k, v[0]) for k, v in metrics_config.items()],
        on_select=on_metric_select,
    )

    record_status_text = ft.Text(value="", color=ft.Colors.BLACK, size=14)

    def start_recording(e):
        nonlocal is_recording, record_start_time
        with chart_lock:
            recorded_rows.clear()
            record_start_time = time.perf_counter()
            is_recording = True
        btn_start_record.disabled = True
        btn_stop_record.disabled = False
        record_status_text.value = "Nagrywanie..."
        record_status_text.color = ft.Colors.RED
        page.update()

    def stop_recording(e):
        nonlocal is_recording, measure_index
        with chart_lock:
            is_recording = False
            rows_to_save = list(recorded_rows)

        charts_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "feedback_charts")
        os.makedirs(charts_dir, exist_ok=True)

        while os.path.exists(os.path.join(charts_dir, f"servos_charts_{measure_index}.csv")):
            measure_index += 1

        filename = f"servos_charts_{measure_index}.csv"
        filepath = os.path.join(charts_dir, filename)
        header = ["time_s"]
        for i in range(6):
            for key in ("pos", "temp", "volt", "current", "move", "load", "speed"):
                header.append(f"s{i+1}_{key}")

        with open(filepath, mode="w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(header)
            writer.writerows(rows_to_save)

        measure_index += 1
        btn_start_record.disabled = False
        btn_stop_record.disabled = True
        record_status_text.value = f"Zapisano: feedback_charts/{filename} ({len(rows_to_save)} probek)"
        record_status_text.color = ft.Colors.GREEN
        page.update()

    btn_start_record = ft.Button(
        content="Zacznij nagrywanie",
        on_click=start_recording,
    )

    btn_stop_record = ft.Button(
        content="Zakoncz nagrywanie",
        on_click=stop_recording,
        disabled=True,
    )

    charts_grid = ft.Column(
        controls=[
            ft.Row(
                controls=[
                    ft.Container(
                        content=chart_canvases[row_idx * 2 + col_idx],
                        border=ft.Border.all(1, "#172033"),
                        alignment=ft.Alignment.CENTER,
                    )
                    for col_idx in range(2)
                ],
                spacing=20,
                alignment=ft.MainAxisAlignment.CENTER,
            )
            for row_idx in range(3)
        ],
        spacing=12,
        alignment=ft.MainAxisAlignment.CENTER,
        horizontal_alignment=ft.CrossAxisAlignment.CENTER,
    )

    charts_widget = ft.Column(
        controls=[
            ft.Row(
                controls=[
                    metric_dropdown,
                    btn_start_record,
                    btn_stop_record,
                    record_status_text,
                ],
                spacing=20,
                alignment=ft.MainAxisAlignment.CENTER,
                vertical_alignment=ft.CrossAxisAlignment.CENTER,
            ),
            charts_grid,
        ],
        alignment=ft.MainAxisAlignment.CENTER,
        horizontal_alignment=ft.CrossAxisAlignment.CENTER,
        spacing=12,
    )

    def on_tab_change(e):
        if tabs.selected_index == 1:
            refresh_charts()
            page.update()

    tabs = ft.Tabs(
        selected_index=0,
        length=2,
        expand=True,
        on_change=on_tab_change,
        content=ft.Column(
            expand=True,
            controls=[
                ft.TabBar(
                    tab_alignment=ft.TabAlignment.START,
                    label_color="#172033",
                    unselected_label_color=ft.Colors.GREY_600,
                    indicator_color="#172033",
                    tabs=[
                        ft.Tab(label="Panel sterowania"),
                        ft.Tab(label="Wykresy"),
                    ],
                ),
                ft.TabBarView(
                    expand=True,
                    controls=[
                        ft.Container(content=main_widget, alignment=ft.Alignment.CENTER),
                        ft.Container(content=charts_widget, alignment=ft.Alignment.CENTER),
                    ],
                ),
            ],
        ),
    )

    refresh_charts()
    page.add(tabs)


    #-----------------
    # Module depends for asynchronic receive feedback data 
    # from servo controler and print in gui
    #-----------------

    conn.on_feedback = on_feedback_received
    threading.Thread(target=conn.recvFeedback, daemon=True).start()

    async def update_gui():

        while True:
            try:
                angles = np.zeros(6)

                for idx in range(6):

                    pos_in_angle = int(conn.pos_array[idx])

                    pos_in_angle = pos_in_angle/4095 * 360

                    angles[idx] = pos_in_angle

                    temp_val = int(conn.temp_array[idx])
                    voltage_val = int(conn.voltage_array[idx]) * 0.1
                    current_val = int(conn.current_array[idx]) * 0.0065
                    move_val = int(conn.move_array[idx])
                    load_val = int(conn.load_array[idx]) * 0.1
                    speed_val = int(conn.speed_array[idx])

                    temp_text[idx].value = f"{temp_val} °C"
                    pos_text[idx].value = f"{pos_in_angle:.2f}° ({int(conn.pos_array[idx])})"
                    voltage_text[idx].value = f"{voltage_val:.1f} V"
                    current_text[idx].value = f"{current_val:.3f} A"
                    move_text[idx].value = f"{move_val}"
                    load_text[idx].value = f"{load_val:.1f} %"
                    speed_text[idx].value = f"{speed_val} st/s"
                    global_servo_baner[idx].value = f"{pos_in_angle:.1f}"

                # update position of efektor based on FK algorithm

                angles_converted = robot.angleConvertToMathModel(angles)

                with np.errstate(invalid="ignore", divide="ignore"):
                    X, Y, Z, roll, pitch, yaw = robot.forwardKinematic(angles_converted)

                if np.isfinite(X) and np.isfinite(Y) and np.isfinite(Z) and np.isfinite(roll) and np.isfinite(pitch) and np.isfinite(yaw):
                    effector_pos_X.value = f"X: {X:.3f}"
                    effector_pos_Y.value = f"Y: {Y:.3f}"
                    effector_pos_Z.value = f"Z: {Z:.3f}"
                    effector_pos_r.value = f"roll: {np.rad2deg(roll):.2f}"
                    effector_pos_p.value = f"pitch: {np.rad2deg(pitch):.2f}"
                    effector_pos_y.value = f"yaw: {np.rad2deg(yaw):.2f}"

                if tabs.selected_index == 1:
                    refresh_charts()

                page.update()
            except Exception as err:
                print(f"Blad aktualizacji GUI: {err}")
            await asyncio.sleep(0.1)

    page.run_task(update_gui)


ft.run(main)