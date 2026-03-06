import can
import time
import struct
import lk_motor_cpp

def move_multiple_and_wait(motors, targets_deg, speeds_dps, tolerance=1.0, timeout=5.0):
    """
    Realizuje pseudo-równoczesny ruch wielu silników i czeka na ich dojechanie do celu.
    """
    if not motors:
        return True

    # 1. Faza wysyłania (pętla for): Wysyłanie komend ruchu 0xA4 po kolei.
    for motor, target, speed in zip(motors, targets_deg, speeds_dps):
        motor.move_to(target, speed)
        
    start_time = time.time()
    shared_bus = motors[0]._bus 
    
    # 2. Faza oczekiwania (pętla while): Oczekiwanie na dojechanie wszystkich silników do celu.
    while (time.time() - start_time) < timeout:
        
        # Odpytywanie silników o ich aktualny kąt (komenda 0x92).
        for motor in motors:
            motor.request_angle()
            
        # Zbieranie odpowiedzi z magistrali CAN (czyścimy bufor przez okienko 50ms)
        read_start = time.time()
        while (time.time() - read_start) < 0.05:
            msg = shared_bus.recv(timeout=0.01)
            if msg:
                # Identyfikacja silnika na podstawie ID odpowiedzi (0x140 + ID)
                for motor in motors:
                    if msg.arbitration_id == (0x140 + motor.id):
                        motor.process_feedback(msg.data)
                        break
                        
        # Sprawdzanie warunku zakończenia: czy wszystkie dotarły na miejsce w ramach tolerancji
        all_reached = True
        for motor, target in zip(motors, targets_deg):
            diff = abs(motor.current_angle - target)
            if diff > tolerance:
                all_reached = False
                break 
                
        if all_reached:
            print("-> Wszystkie silniki osiągnęły pozycje docelowe!")
            return True
            
    print("-> BŁĄD: Timeout! Nie wszystkie silniki dotarły na miejsce.")
    for motor, target in zip(motors, targets_deg):
        print(f"Silnik {motor.id}: cel {target}°, aktualnie {motor.current_angle:.2f}°")
        
    return False


class Motor:
    def __init__(self, motor_id, bus_logic, bus_hw):
        self.id = motor_id
        self._logic = bus_logic
        self._bus = bus_hw
        
        self.current_angle = 0.0
        self.is_enabled = False

    def _send(self, cpp_frame):
        msg = can.Message(
            arbitration_id=cpp_frame.id,
            data=cpp_frame.data,
            is_extended_id=False
        )
        try:
            self._bus.send(msg)
        except can.CanError:
            print(f"Błąd magistrali CAN przy silniku {self.id}")

    def enable(self):
        """Włącza silnik (Komenda 0x88)[cite: 49, 54]."""
        frame = self._logic.motor_on(self.id)
        self._send(frame)
        self.is_enabled = True

    def disable(self):
        """Wyłącza silnik (Komenda 0x80)[cite: 42, 46]."""
        frame = self._logic.motor_off(self.id)
        self._send(frame)
        self.is_enabled = False

    def request_angle(self):
        """Wysyła zapytanie o aktualny kąt wieloobrotowy (Komenda 0x92)[cite: 254, 256]."""
        frame = self._logic.read_multi_angle(self.id)
        self._send(frame)

    def calibrate_zero_position(self):
        """
        Zapisuje obecną pozycję jako 0 stopni do pamięci ROM silnika jako pozycję początkową (Komenda 0x19).
        UWAGA: Zmiana wejdzie w życie dopiero po restarcie zasilania.
        Nie używaj często, gdyż obniża to żywotność chipu ROM.
        """
        print(f"[!] Kalibracja zera silnika {self.id}. Zapisuję do ROM...")
        frame = self._logic.write_current_pos_as_zero(self.id)
        self._send(frame)
        print("[!] WYMAGANY RESTART ZASILANIA SILNIKA ABY ZMIANA WESZŁA W ŻYCIE.")

    def move_to(self, angle_deg, speed_dps=180):
        """
        Ruch do kąta wieloobrotowego (Komenda 0xA4)[cite: 121, 125].
        1 jednostka to 0.01°[cite: 123].
        """
        raw_angle = int(angle_deg * 100)
        frame = self._logic.multi_loop_angle_control_2(self.id, raw_angle, speed_dps)
        self._send(frame)

    def process_feedback(self, data):
        if not data or len(data) < 8:
            return

        cmd_byte = data[0]

        # Odpowiedź komendy read_multi_angle (0x92) [cite: 256, 262]
        if cmd_byte == 0x92:
            sign_byte = b'\xff' if data[7] >= 128 else b'\x00'
            raw_bytes = bytes(data[1:8]) + sign_byte
            raw_angle = struct.unpack('<q', raw_bytes)[0]
            self.current_angle = raw_angle / 100.0


class RobotDog:
    def __init__(self, interface='vcan0', channel='can0'):
        self.bus_hw = can.Bus(interface='socketcan', channel='can0', bitrate=1000000)
        self.logic = lk_motor_cpp.LKMotorBus()

        # Inicjalizacja trzech silników dla jednej nogi: biodro (1), udo (2), łydka (3)
        self.motor_hip = Motor(1, self.logic, self.bus_hw)
        self.motor_thigh = Motor(2, self.logic, self.bus_hw)
        self.motor_calf = Motor(3, self.logic, self.bus_hw)
        
        self.leg_motors = [self.motor_hip, self.motor_thigh, self.motor_calf]

    def enable_all(self):
        print("Włączanie silników...")
        for motor in self.leg_motors:
            motor.enable()
            
    def disable_all(self):
        print("Wyłączanie silników...")
        for motor in self.leg_motors:
            motor.disable()

    def shutdown(self):
        self.disable_all()
        self.bus_hw.shutdown()


def calibrate_once():
    dog = RobotDog()
    motor_1 = dog.legs["FL"].hip # Silnik ID 1
    
    # 1. Włącz silnik
    motor_1.enable()
    time.sleep(0.5)
    
    # 2. Wyślij komendę zapisu zera do ROM (0x19)
    # Ta komenda zapisuje obecną pozycję jako punkt początkowy[cite: 7, 242, 245].
    print("Zapisywanie punktu zero do pamięci silnika...")
    motor_1.calibrate_zero_position() 
    
    # 3. Poczekaj na potwierdzenie (opcjonalnie)
    time.sleep(1)
    print("Gotowe. Teraz WYŁĄCZ I WŁĄCZ zasilanie robota.")
    # Komenda będzie ważna dopiero po zresetowaniu zasilania.
    
    dog.shutdown()

if __name__ == "__main__":
    calibrate_once()