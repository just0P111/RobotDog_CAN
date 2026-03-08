import math
import time
import socket
import json
from kinematics_raw import calcRobotKinematics, Lp

def rad_to_deg(radians):
    return [angle * (180.0 / math.pi) for angle in radians]
#zamieniamy rasdiny na stopnie


def main():

# Set up the UDP broadcast socket
    UDP_IP = "127.0.0.1" # Localhost (your computer)
    UDP_PORT = 5005      # Arbitrary port number
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


    target_rotation = [(0.0, 0.2, 0.0), (0.0, 0.4, 0.0), (0.0, 0.6, 0.0), (0.0, 0.8, 0.0), (0.0, 1.0, 0.0)]
    target_translation = [(0, 0, -5), (0, 0, -10), (0, 0, -15), (0, 0, -20), (0, 0, -25)]
#ustawimy poztcje ciała robotapieska, czyli obrót (roll, pitch, yaw) i translację (x, y, z)


    for i in range(len(target_rotation)):
        ik_results = calcRobotKinematics(Lp, angles=target_rotation[i], center=target_translation[i])
        lf_angles_rad = ik_results["legs"]["LF"]["angles"]
        lf_angles_deg = rad_to_deg(lf_angles_rad)
    #używamy pliku kinematics_raw do obliczenia kinematyki i zaminiamy wyniki na stopnie
        

        time.sleep(0.01)
        motor1_angle = round(lf_angles_deg[0], 2)
        motor2_angle = round(lf_angles_deg[1], 2)
        motor3_angle = round(lf_angles_deg[2], 2)
        print(f"{motor1_angle}, {motor2_angle}, {motor3_angle}")
    #nasze zmienne do silników to round(lf_angles_deg[0], 2), round(lf_angles_deg[1], 2), round(lf_angles_deg[2], 2) To wartości kątów z zaokrągleniem do 2 miejsca po przecinku.


        data = {"motor1": motor1_angle, "motor2": motor2_angle, "motor3": motor3_angle}
        sock.sendto(json.dumps(data).encode(), (UDP_IP, UDP_PORT))
    # Pack the variables into a JSON dictionary and broadcast them


    sock.close() # Zamykamy gniazdo po zakończeniu wysyłania danych
if __name__ == "__main__":
    main()