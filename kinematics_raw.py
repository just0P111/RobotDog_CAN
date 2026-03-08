import numpy as np
from math import pi, sin, cos, sqrt, atan2, acos
from config import l1, l2, l3, l4, L, W, body_rot, body_pos
from fw_kinematics import position_test

sHp = sin(pi/2)
cHp = cos(pi/2)
Lo = np.array([0, 0, 0, 1])

Lp = np.array((4, 4))
"""
# Target points for the 4 feet [x, y, z, 1]
Lp = np.array([
    [40, -130, 60, 1],   # LF
    [40, -130, -60, 1],  # RF
    [-60, -130, 60, 1],  # LB
    [-60, -130, -60, 1]  # RB
])
"""
# ==========================================
# 2. Kinematics Functions
# ==========================================
def bodyIK(body_rot, body_pos):
    """Calculates transformation matrices for the 4 leg mounts based on body rotation/translation"""
    
    # EXPLICIT UNPACKING: Define your exact order here. 
    # Example: (Pitch, Roll, Yaw)
    pitch, roll, yaw = body_rot  
    x, y, z = body_pos           

    # Roll is always the X-axis rotation
    Rx = np.array([
        [1, 0, 0, 0],
        [0, cos(roll), -sin(roll), 0],
        [0, sin(roll), cos(roll), 0],
        [0, 0, 0, 1]
    ])
    
    # Pitch is always the Y-axis rotation
    Ry = np.array([
        [cos(pitch), 0, sin(pitch), 0],
        [0, 1, 0, 0],
        [-sin(pitch), 0, cos(pitch), 0],
        [0, 0, 0, 1]
    ])
    
    # Yaw is always the Z-axis rotation
    Rz = np.array([
        [cos(yaw), -sin(yaw), 0, 0],
        [sin(yaw), cos(yaw), 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])
    
    Rxyz = Rx @ Ry @ Rz

    # Use the unpacked x, y, z
    T = np.array([[0,0,0,x], [0,0,0,y], [0,0,0,z], [0,0,0,0]])
    Tm = T + Rxyz

    return [
        Tm @ np.array([[cHp, 0, sHp, L/2], [0, 1, 0, 0], [-sHp, 0, cHp, W/2], [0, 0, 0, 1]]),   # LF
        Tm @ np.array([[cHp, 0, sHp, L/2], [0, 1, 0, 0], [-sHp, 0, cHp, -W/2], [0, 0, 0, 1]]),  # RF
        Tm @ np.array([[cHp, 0, sHp, -L/2], [0, 1, 0, 0], [-sHp, 0, cHp, W/2], [0, 0, 0, 1]]),  # LB
        Tm @ np.array([[cHp, 0, sHp, -L/2], [0, 1, 0, 0], [-sHp, 0, cHp, -W/2], [0, 0, 0, 1]])  # RB
    ]

def legIK(point):
    """Calculates the 3 joint angles (theta1, theta2, theta3) needed to reach a point"""
    x, y, z = point[0], point[1], point[2]
    
    F = sqrt(x**2 + y**2 - l1**2)
    G = F - l2  
    H = sqrt(G**2 + z**2)
    
    theta1 = -atan2(y, x) - atan2(F, -l1)
    
    # Domain clamping to prevent acos domain math errors during extreme reaches
    D = (H**2 - l3**2 - l4**2) / (2 * l3 * l4)
    D = max(-1.0, min(1.0, D)) 
    
    theta3 = -acos(D) 
    theta2 = atan2(z, G) - atan2(l4 * sin(theta3), l3 + l4 * cos(theta3))
    
    return (theta1, theta2, theta3)

def calcLegPoints(angles):
    """Calculates the 3D coordinates of each joint based on the angles"""
    theta1, theta2, theta3 = angles
    theta23 = theta2 + theta3

    T0 = Lo
    T1 = T0 + np.array([-l1*cos(theta1), l1*sin(theta1), 0, 0])
    T2 = T1 + np.array([-l2*sin(theta1), -l2*cos(theta1), 0, 0])
    T3 = T2 + np.array([-l3*sin(theta1)*cos(theta2), -l3*cos(theta1)*cos(theta2), l3*sin(theta2), 0])
    T4 = T3 + np.array([-l4*sin(theta1)*cos(theta23), -l4*cos(theta1)*cos(theta23), l4*sin(theta23), 0])

    return np.array([T0, T1, T2, T3, T4])

def calcLegPair(Tl, Tr, Ll, Lr):
    """Calculates joint coordinates and angles for a pair of left/right legs"""
    Ix = np.array([[-1,0,0,0], [0,1,0,0], [0,0,1,0], [0,0,0,1]]) # Inversion matrix for right legs
    
    # Left Leg
    left_angles = legIK(np.linalg.inv(Tl) @ Ll)
    left_points = [Tl @ x for x in calcLegPoints(left_angles)]
    
    # Right Leg
    right_angles = legIK(Ix @ np.linalg.inv(Tr) @ Lr)
    right_points = [Tr @ Ix @ x for x in calcLegPoints(right_angles)]
    
    return {
        "left": {"angles": left_angles, "points": left_points},
        "right": {"angles": right_angles, "points": right_points}
    }

def calcRobotKinematics(Lp, angles, center):
    """Generates the full robot coordinate calculations"""
    omega, phi, psi = angles
    xm, ym, zm = center

    # 1. Calculate body position matrices
    Tlf, Trf, Tlb, Trb = bodyIK(angles, center)
    
    # 2. Calculate the main body chassis corners
    FP = [0, 0, 0, 1]
    CP = [x @ FP for x in [Tlf, Trf, Tlb, Trb]]

    # 3. Calculate the legs
    front_legs = calcLegPair(Tlf, Trf, Lp[0], Lp[1])
    back_legs = calcLegPair(Tlb, Trb, Lp[2], Lp[3])
    
    return {
        "body_corners": CP,
        "legs": {
            "LF": front_legs["left"],
            "RF": front_legs["right"],
            "LB": back_legs["left"],
            "RB": back_legs["right"]
        }
    }

# ==========================================
# 3. Execution & Results
# ==========================================

# Top-level execution removed to avoid referencing `results` before it's defined;
# use the guarded __main__ block below to compute and print results.

if __name__ == "__main__":
    Lp = position_test()  # Get foot positions from the forward kinematics test
    results = calcRobotKinematics(Lp, angles=body_rot, center=body_pos)
    labels = ["LF", "RF", "LB", "RB"]
    print("\n=== LEG JOINT ANGLES (Degrees) ===")
    for leg_name, leg_data in results["legs"].items():
        angles_deg = [round(a * (180/pi), 2) for a in leg_data["angles"]]
        print(f"{leg_name}: Theta1={angles_deg[0]}°, Theta2={angles_deg[1]}°, Theta3={angles_deg[2]}°")
