import time
import numpy as np
from math import pi, sin, cos
#from motor_com import dog
from config import l1, l2, l3, l4, L, W, body_rot, body_pos
import math



def check_robot_posture(robot):
    print("--- Aktualny stan stawów robota ---")
    
    # 1. Wyślij prośby do wszystkich silników we wszystkich nogach
    for leg_name, leg in robot.legs.items():
        for joint in leg.joints:
            joint.request_angle()
    
    # 2. Daj magistrali chwilę na zebranie odpowiedzi (0.25ms na silnik wg dokumentacji) [cite: 37]
    # Dla 12 silników wystarczy ok. 10-20ms
    time.sleep(0.05)
    
    # 3. Odbierz i przetwórz wiadomości z bufora CAN
    # W Twoim systemie wymaga to odczytu z self.bus_hw
    while True:
        msg = robot.bus_hw.recv(timeout=0.001)
        if msg is None:
            break # Brak więcej wiadomości w buforze
            
        # Dopasuj wiadomość do odpowiedniego silnika
        for leg in robot.legs.values():
            for joint in leg.joints:
                if msg.arbitration_id == (0x140 + joint.id):
                    joint.process_feedback(msg.data)

    # 4. Wyświetl wyniki
    for name, leg in robot.legs.items():
        angles = [round(j.current_angle, 2) for j in leg.joints]
        print(angles)
    # 5. Create a structured dictionary of angles
    all_legs = []
    for leg in robot.legs.values():
        leg_data = [math.radians(j.current_angle) for j in leg.joints]
        all_legs.append(leg_data)

    return all_legs

def calc_local_foot_pos(angles):
    """
    Oblicza lokalne współrzędne [x, y, z, 1] stopy na podstawie kątów z silników.
    To bezpośrednie, zoptymalizowane rozwinięcie Twoich transformacji T0 -> T4.
    """
    t1, t2, t3 = angles
    t23 = t2 + t3
    
    x = -l1*cos(t1) - l2*sin(t1) - l3*sin(t1)*cos(t2) - l4*sin(t1)*cos(t23)
    y =  l1*sin(t1) - l2*cos(t1) - l3*cos(t1)*cos(t2) - l4*cos(t1)*cos(t23)
    z =  l3*sin(t2) + l4*sin(t23)
    print(f"Local foot position for angles {angles}: {round(x, 2)}, {round(y, 2)}, {round(z, 2)}")
    return np.array([x, y, z, 1])


def calculate_fk(angles_dict, body_rot, body_pos):
    """
    Oblicza globalne pozycje wszystkich 4 stóp w przestrzeni 3D.
    
    angles_dict: słownik z kątami z silników, np.: 
                 {'LF': [t1, t2, t3], 'RF': [t1, t2, t3], ...}
    body_rot:    (omega, phi, psi)
    body_pos:    (xm, ym, zm)
    """
    omega, phi, psi = body_rot
    xm, ym, zm = body_pos

    # Macierze rotacji i translacji ciała
    Rx = np.array([[1, 0, 0, 0], [0, cos(omega), -sin(omega), 0], [0, sin(omega), cos(omega), 0], [0, 0, 0, 1]])
    Ry = np.array([[cos(phi), 0, sin(phi), 0], [0, 1, 0, 0], [-sin(phi), 0, cos(phi), 0], [0, 0, 0, 1]])
    Rz = np.array([[cos(psi), -sin(psi), 0, 0], [sin(psi), cos(psi), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
    
    Rxyz = Rx @ Ry @ Rz
    T = np.array([[0,0,0,xm], [0,0,0,ym], [0,0,0,zm], [0,0,0,0]])
    Tm = T + Rxyz

    sHp, cHp = sin(pi/2), cos(pi/2)
    
    # Macierze transformacji dla mocowań nóg
    # (Assuming L and W are defined globally or passed as arguments)
    T_mounts = {
        'LF': Tm @ np.array([[cHp, 0, sHp,  L/2], [0, 1, 0, 0], [-sHp, 0, cHp,  W/2], [0, 0, 0, 1]]),
        'RF': Tm @ np.array([[cHp, 0, sHp,  L/2], [0, 1, 0, 0], [-sHp, 0, cHp, -W/2], [0, 0, 0, 1]]),
        'LB': Tm @ np.array([[cHp, 0, sHp, -L/2], [0, 1, 0, 0], [-sHp, 0, cHp,  W/2], [0, 0, 0, 1]]),
        'RB': Tm @ np.array([[cHp, 0, sHp, -L/2], [0, 1, 0, 0], [-sHp, 0, cHp, -W/2], [0, 0, 0, 1]])
    }

    # Macierz inwersji dla prawych nóg
    Ix = np.array([[-1,0,0,0], [0,1,0,0], [0,0,1,0], [0,0,0,1]])
    
    feet_positions = {}
    
    for leg, angles in angles_dict.items():
        local_pos = calc_local_foot_pos(angles) # Assuming this returns a 4x1 vector
        
        if leg in ['RF', 'RB']:
            # Prawe nogi
            feet_positions[leg] = T_mounts[leg] @ Ix @ local_pos
        else:
            # Lewe nogi
            feet_positions[leg] = T_mounts[leg] @ local_pos
            
    # --- NEW CODE: Formating output into the Lp array ---
    
    # Define the exact order you want the rows in
    leg_order = ['LF', 'RF', 'LB', 'RB']
    
    # Extract, flatten (to convert 4x1 column vectors to 1D rows), and store in a list
    ordered_positions = [feet_positions[leg].flatten() for leg in leg_order]
    
    # Convert the list of 1D arrays into a single 4x4 NumPy array
    Lp = np.array(ordered_positions)
    
    return Lp


def position_test():
    # Convert your intended degrees into radians for the math functions
    angles = {
        'LF': [math.radians(-45.0), math.radians(45.0), math.radians(-45.0)],
        'RF': [math.radians(45.0),  math.radians(45.0), math.radians(-45.0)],
        'LB': [math.radians(-45.0), math.radians(45.0), math.radians(-45.0)],
        'RB': [math.radians(45.0),  math.radians(45.0), math.radians(-45.0)]
    }
    #angles = check_robot_posture(dog)
    Lp = calculate_fk(angles, body_rot=(0.0, 0.0, 0.0), body_pos=(0.0, 0.0, 0.0))
    return Lp

if __name__ == "__main__":
    # Changed here as well
    angles = {
        'LF': [45.0, 45.0, 0.0],
        'RF': [45.0, 45.0, 0.0],
        'LB': [45.0, 45.0, 0.0],
        'RB': [45.0, 45.0, 0.0]
    }
    #angles = check_robot_posture(dog)
    Lp = calculate_fk(angles, body_rot=(0.0, 0.0, 0.0), body_pos=(0.0, 0.0, 0.0))
    print(Lp)
