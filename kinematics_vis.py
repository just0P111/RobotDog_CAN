
import numpy as np
import matplotlib.pyplot as plt
from math import pi, sin, cos, sqrt, atan2, acos

# ==========================================
# 1. Robot Parameters & Dimensions
# ==========================================
l1 = 30   # Coxa length
l2 = 30   # Femur offset
l3 = 80   # Femur length
l4 = 80   # Tibia length

L = 120  # Body Length
W = 90    # Body Width

sHp = sin(pi/2)
cHp = cos(pi/2)
Lo = np.array([0, 0, 0, 1])

# Target points for the 4 feet [x, y, z, 1]
Lp = np.array([
    [113.6, -105.39, 68.07, 1],  # LF
    [-145.12, -54.34, 68.07, 1],  # RF
    [113.6, -105.39, 68.07, 1],  # LB
    [-145.12, -54.34, 68.07, 1]   # RB
])

# ==========================================
# 2. View Setup
# ==========================================
def setupView(limit):
    """Initializes a 3D matplotlib view"""
    fig = plt.figure(figsize=(8, 6))
    ax = fig.add_subplot(111, projection='3d')
    ax.set_xlim([-limit, limit])
    ax.set_ylim([-limit, limit])
    ax.set_zlim([-limit, limit])
    ax.set_xlabel('X (Forward)')
    ax.set_ylabel('Z (Up)')
    ax.set_zlabel('Y (Side)')
    return ax

# ==========================================
# 3. Kinematics Functions
# ==========================================
def bodyIK(omega, phi, psi, xm, ym, zm):
    """Calculates transformation matrices for the 4 leg mounts based on body rotation/translation"""
    Rx = np.array([
        [1, 0, 0, 0],
        [0, cos(omega), -sin(omega), 0],
        [0, sin(omega), cos(omega), 0],
        [0, 0, 0, 1]
    ])
    Ry = np.array([
        [cos(phi), 0, sin(phi), 0],
        [0, 1, 0, 0],
        [-sin(phi), 0, cos(phi), 0],
        [0, 0, 0, 1]
    ])
    Rz = np.array([
        [cos(psi), -sin(psi), 0, 0],
        [sin(psi), cos(psi), 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])
    Rxyz = Rx @ Ry @ Rz

    T = np.array([[0,0,0,xm], [0,0,0,ym], [0,0,0,zm], [0,0,0,0]])
    Tm = T + Rxyz

    return [
        Tm @ np.array([[cHp, 0, sHp, L/2], [0, 1, 0, 0], [-sHp, 0, cHp, W/2], [0, 0, 0, 1]]),   # Left Front
        Tm @ np.array([[cHp, 0, sHp, L/2], [0, 1, 0, 0], [-sHp, 0, cHp, -W/2], [0, 0, 0, 1]]),  # Right Front
        Tm @ np.array([[cHp, 0, sHp, -L/2], [0, 1, 0, 0], [-sHp, 0, cHp, W/2], [0, 0, 0, 1]]),  # Left Back
        Tm @ np.array([[cHp, 0, sHp, -L/2], [0, 1, 0, 0], [-sHp, 0, cHp, -W/2], [0, 0, 0, 1]])  # Right Back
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
    
    theta3 = acos(D) 
    theta2 = atan2(z, G) - atan2(l4 * sin(theta3), l3 + l4 * cos(theta3))
    print(theta1*(180/pi), theta2*(180/pi), theta3*(180/pi))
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

# ==========================================
# 4. Rendering Functions
# ==========================================
def drawLegPoints(ax, p):
    """Plots a single leg on the provided axis"""
    # Note: Plotted as (X, Z, Y) to align with standard 3D visual orientation
    ax.plot([x[0] for x in p], [x[2] for x in p], [x[1] for x in p], 'k-', lw=3)
    ax.plot([p[0][0]], [p[0][2]], [p[0][1]], 'bo', lw=2) # Hip
    ax.plot([p[4][0]], [p[4][2]], [p[4][1]], 'ro', lw=2) # Foot

def drawLegPair(ax, Tl, Tr, Ll, Lr):
    """Calculates and plots a pair of left/right legs"""
    Ix = np.array([[-1,0,0,0], [0,1,0,0], [0,0,1,0], [0,0,0,1]]) # Inversion matrix for right legs
    
    # Left Leg
    left_angles = legIK(np.linalg.inv(Tl) @ Ll)
    left_points = [Tl @ x for x in calcLegPoints(left_angles)]
    drawLegPoints(ax, left_points)
    
    # Right Leg
    right_angles = legIK(Ix @ np.linalg.inv(Tr) @ Lr)
    right_points = [Tr @ Ix @ x for x in calcLegPoints(right_angles)]
    drawLegPoints(ax, right_points)

def drawRobot(Lp, angles, center):
    """Generates the full robot plot"""
    ax = setupView(200)
    ax.view_init(elev=12., azim=28)
    
    omega, phi, psi = angles
    xm, ym, zm = center

    # 1. Calculate body position matrices
    Tlf, Trf, Tlb, Trb = bodyIK(omega, phi, psi, xm, ym, zm)
    
    # 2. Draw the main body chassis
    FP = [0, 0, 0, 1]
    CP = [x @ FP for x in [Tlf, Trf, Tlb, Trb]]
    CPs = [CP[x] for x in [0, 1, 3, 2, 0]] # Connect the corners to draw a rectangle
    ax.plot([x[0] for x in CPs], [x[2] for x in CPs], [x[1] for x in CPs], 'bo-', lw=2)

    # 3. Draw the legs
    drawLegPair(ax, Tlf, Trf, Lp[0], Lp[1]) # Front legs
    drawLegPair(ax, Tlb, Trb, Lp[2], Lp[3]) # Back legs
    
    plt.show()

# ==========================================
# 5. Execution
# ==========================================
# Roll (omega), Pitch (phi), Yaw (psi) | X, Y, Z translation
drawRobot(Lp, angles=(0.0, 0, 0.2), center=(0, 0, 0))
