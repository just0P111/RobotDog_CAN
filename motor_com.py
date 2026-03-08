
import time
import socket
import json
from motor_class import RobotDog, move_multiple_and_wait
   
l1, l2, l3, l4 = 30, 30, 80, 80
L, W = 120, 90

dog = RobotDog(interface='socketcan', channel='can0')

def motor_com():
    print("Inicjalizacja CAN")
    test_motor = dog.legs["FL"].joints[0] 
#aktywujemy magistrale can do kontroli silników


    print(f"Włączanie silnika ID: {test_motor.id}")
    test_motor.enable()
    time.sleep(1) 
#aktywacja silnika (musi być w stanie eneable) i mówi nam które id bo mi sie zawsze jebie 


    speed = 100
    # Set up the UDP listening socket
    UDP_IP = "127.0.0.1"
    UDP_PORT = 5005
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))
    
    print("Nasłuchiwanie na dane z kinematyki...")
#dostajemy pozycję wsztkich 3 silników na lewej nodze z przodu ale używamy tylko jednego silniia więc wpisałem to
    try:
        while True:
            # This will wait until it receives data from the IK script
            data, addr = sock.recvfrom(1024) 
            angles = json.loads(data.decode())

            target_angle = angles["motor2"] # Extract motor2_angle from the broadcast

            print(target_angle)
            
            success = move_multiple_and_wait(
                motors=[test_motor],
                targets_deg=[target_angle],
                speeds_dps=[speed],
                tolerance=0.5,
                timeout=1.0 # Shorter timeout for real-time responsiveness
            )
            
    except KeyboardInterrupt:
        # Press Ctrl+C to safely exit the loop and shut down
        print("Przerwano")
    
    finally:
        if success:
            print("SUKCES!")
            print("Powrót do pozycji 0 stopni")
            time.sleep(2)
            move_multiple_and_wait(
                motors=[test_motor],
                targets_deg=[0.0],
                speeds_dps=[speed],
                tolerance=1.5,
                timeout=5.0
        )
    
        else:
            print("PORAŻKA") 
    time.sleep(1) 
    dog.shutdown()
    sock.close()

if __name__ == "__main__":
    motor_com()