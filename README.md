
Niniejsza dokumentacja opisuje sposób obsługi silników LK-TECH przy użyciu modułu lk_motor_cpp stworzonego w C++ i udostępnionego dla języka Python przez pybind11. System ten pozwala na niskopoziomowe generowanie ramek protokołu CAN V2.35.
Adresowanie i parametry magistrali

    Identyfikacja: Każdy silnik na magistrali musi posiadać unikalne ID w zakresie od 1 do 32.

    ID ramki: Komendy dla pojedynczych silników są wysyłane na identyfikatorze CAN równym 0x140+ID silnika.

    Format ramki: Standardowa ramka danych (Standard Frame), DLC wynosi 8 bajtów.

    Baud rate: Domyślna prędkość magistrali to 1Mbps.

Inicjalizacja modułu

W skrypcie Python należy zaimportować skomplowany moduł i zainicjalizować klasę magistrali:
Python

import lk_motor_cpp

# Inicjalizacja klasy generującej ramki
motor_bus = lk_motor_cpp.LKMotorBus()

Dostępne tryby sterowania
1. Zarządzanie stanem silnika

Przed przystąpieniem do sterowania ruchem, silnik musi znajdować się w odpowiednim trybie:

    motor_on(motor_id): Przełącza silnik w stan aktywny. Dioda LED zmienia stan z migania na światło ciągłe.

    motor_off(motor_id): Wyłącza silnik, czyści wcześniejsze komendy i zeruje liczbę obrotów. Silnik nadal odpowiada na zapytania, ale nie generuje momentu obrotowego.

2. Sterowanie momentem (Torque Control)

Używane do bezpośredniej kontroli prądu kwadraturowego (iq).

    Metoda: torque_control(motor_id, iqControl)

    Zakres danych: Parametr iqControl przyjmuje wartości od -2048 do 2048.

    Skalowanie: Dla silników serii MF wartość 2048 odpowiada natężeniu 16.5A.

3. Sterowanie prędkością (Speed Control)

Kontrola prędkości obrotowej w pętli zamkniętej.

    Metoda: speed_control(motor_id, speedControl)

    Skalowanie: Jednostką jest 0.01 dps/LSB (stopni na sekundę).

    Przykład: Aby uzyskać prędkość 100 dps, należy wysłać wartość 10000.

4. Sterowanie kątem (Multi-loop Angle Control 2)

Umożliwia precyzyjne ustawienie pozycji z limitem prędkości.

    Metoda: multi_loop_angle_control_2(motor_id, angleControl, maxSpeed)

    Kąt: Wartość angleControl (int32_t) wyrażona jest w 0.01 stopnia na jednostkę (np. 36000 to 360°).

    Prędkość: Parametr maxSpeed ogranicza maksymalną prędkość ruchu (1 dps/LSB).

Sterowanie grupowe (Multi-Motor)

Dla synchronizacji nóg robota psa przewidziano komendę zbiorczą:

    ID ramki: 0x280.

    Funkcja: multi_torque_control(iq1, iq2, iq3, iq4)

    Adresowanie: Steruje jednocześnie silnikami o ID 1, 2, 3 oraz 4.

    Parametry: Przyjmuje cztery wartości prądu (int16_t) w zakresie od -2000 do 2000 każda.

Monitorowanie stanu i błędy

Komenda read_state_1(motor_id) pozwala na pobranie parametrów krytycznych:
Parametr	Jednostka / Interpretacja
Temperatura	

1°C na LSB 
Napięcie	

0.1V na LSB 
Error State	

Bit 0: Za niskie napięcie; Bit 3: Przegrzanie 
Przykład implementacji
Python

import lk_motor_cpp

bus = lk_motor_cpp.LKMotorBus()

# Aktywacja silnika nr 1
frame = bus.motor_on(1)
# Wyślij 'frame.data' na magistralę używając ID 'frame.id'

# Ruch do pozycji 180 stopni z prędkością 90 dps
pos_frame = bus.multi_loop_angle_control_2(1, 18000, 90)

# Odczyt temperatury i błędów
status_frame = bus.read_state_1(1)






sudo ip link set can0 type can bitrate 1000000
sudo ip link set up can0

sudo ip link set down can0

Zero calibration protocoll: 
dog = RobotDog(interface='socketcan', channel='can0') 
    
    # Wywołanie dla lewej przedniej nogi (FL), silnik biodra
    motor_1 = dog.legs["FL"].hip 
    
    motor_1.enable()
    time.sleep(0.5)
    
    print("Zapisywanie punktu zero do pamięci silnika...")
    motor_1.calibrate_zero_position() 
    
    time.sleep(1)
    print("Gotowe. Teraz WYŁĄCZ I WŁĄCZ zasilanie robota (konieczne do załadowania ROM).")
    
    dog.shutdown()











    import math

import time
import math
from kinematics_raw import calcRobotKinematics, Lp
from motor_class import RobotDog, Leg, move_multiple_and_wait

def rad_to_deg(radians_tuple):
    return [angle * (180.0 / math.pi) for angle in radians_tuple]

def main():
    print("Initializing CAN bus and motors...")
    dog = RobotDog(interface='socketcan', channel='can0')
    
    try:
        dog.enable_all()
        time.sleep(0.5)

        target_rotation = (0.0, 0.15, 0.0)
        target_translation = (0, 0, -15)

        print(f"Calculating Inverse Kinematics for translation {target_translation}...")
        ik_results = calcRobotKinematics(Lp, angles=target_rotation, center=target_translation)

        lf_angles_rad = ik_results["legs"]["LF"]["angles"]
        lf_angles_deg = rad_to_deg(lf_angles_rad)
        
        print(f"Target LF Joint Angles (Degrees): {lf_angles_deg}")

        speeds_dps = [250, 300, 300]
        
        print("Executing synchronized movement...")
        success = move_multiple_and_wait(
            motors=dog.legs["FL"].joints,
            targets_deg=lf_angles_deg,
            speeds_dps=speeds_dps,
            tolerance=1.5,
            timeout=6.0
        )

        if success:
            print("Target posture achieved successfully!")
        else:
            print("Failed to reach target posture within tolerance/timeout.")

        time.sleep(2)

        print("Returning to neutral zero position...")
        move_multiple_and_wait(
            motors=dog.legs["FL"].joints,
            targets_deg=[0.0, 0.0, 0.0],
            speeds_dps=[150, 150, 150],
            tolerance=1.5
        )

    except KeyboardInterrupt:
        print("\nMovement interrupted by user.")
    finally:
        print("Shutting down robot hardware...")
        dog.shutdown()

if __name__ == "__main__":
    main()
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