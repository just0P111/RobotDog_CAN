import math
import time
from kinematics_raw import calcRobotKinematics, Lp
from motor_class import RobotDog, move_multiple_and_wait

def rad_to_deg(radians):
    return [angle * (180.0 / math.pi) for angle in radians]
#zamieniamy rasdiny na stopnie
def main():

    
    print("Inicjalizacja CAN")
    dog = RobotDog(interface='socketcan', channel='can0')
    test_motor = dog.legs["FL"].joints[0] 
#aktywujemy magistrale can do kontroli silników
    
    
    print(f"Włączanie silnika ID: {test_motor.id}")
    test_motor.enable()
    time.sleep(1) 
#aktywacja silnika (musi być w stanie eneable) i mówi nam które id bo mi sie zawsze jebie 
    
    
    target_rotation = (0.0, 0.2, 0.0)
    target_translation = (0, 0, -5)
#ustawimy poztcje ciała robotapieska, czyli obrót (roll, pitch, yaw) i translację (x, y, z)
    
    
    ik_results = calcRobotKinematics(Lp, angles=target_rotation, center=target_translation)
    lf_angles_rad = ik_results["legs"]["LF"]["angles"]
    lf_angles_deg = rad_to_deg(lf_angles_rad)
#używamy pliku kinematics_raw do obliczenia kinematyki i zaminiamy wyniki na stopnie

    
    print(f"{round(lf_angles_deg[0], 2)}, {round(lf_angles_deg[1], 2)}, {round(lf_angles_deg[2], 2)}")
#nasze zmienne do silników to round(lf_angles_deg[0], 2), round(lf_angles_deg[1], 2), round(lf_angles_deg[2], 2) To wartości kątów z zaokrągleniem do 2 miejsca po przecinku.
    
    
    target_angle = round(lf_angles_deg[2], 2)
    speed = 100 
#dostajemy pozycję wsztkich 3 silników na lewej nodze z przodu ale używamy tylko jednego silniia więc wpisałem to 
    
    
    success = move_multiple_and_wait(
        motors=[test_motor],
        targets_deg=[target_angle],
        speeds_dps=[speed],
        tolerance=0.5,
        timeout=9.0
        )
#używamy funkcji move multiple and wiat z pliku motor_class. Ona powowoduje że silnik sprawdza pozycje i zawsze dojedzie do doanego kąta
    
    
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
if __name__ == "__main__":
    main()