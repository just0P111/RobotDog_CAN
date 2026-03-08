import can
import time
import struct
import lk_motor_cpp

def move_multiple_and_wait(motors, targets_deg, speeds_dps, tolerance=1.0, timeout=5.0):
    """Realizuje pseudo-równoczesny ruch wielu silników i czeka na ich dojechanie do celu."""
    if not motors:
        return True

    for motor, target, speed in zip(motors, targets_deg, speeds_dps):
        motor.move_to(target, speed)
        
    start_time = time.time()
    shared_bus = motors[0]._bus 
    
    while (time.time() - start_time) < timeout:
        for motor in motors:
            motor.request_angle()
            
        read_start = time.time()
        while (time.time() - read_start) < 0.05:
            msg = shared_bus.recv(timeout=0.01)
            if msg:
                for motor in motors:
                    if msg.arbitration_id == (0x140 + motor.id):
                        motor.process_feedback(msg.data)
                        break
                        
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
    return False

class Motor:
    def __init__(self, motor_id, bus_logic, bus_hw):
        self.id = motor_id
        self._logic = bus_logic
        self._bus = bus_hw
        self.current_angle = 0.0
        self.is_enabled = False
        
        # Nowe zmienne dla danych z enkodera
        self.encoder_pos = 0
        self.encoder_raw = 0
        self.encoder_offset = 0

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
        frame = self._logic.motor_on(self.id)
        self._send(frame)
        self.is_enabled = True

    def disable(self):
        frame = self._logic.motor_off(self.id)
        self._send(frame)
        self.is_enabled = False

    def request_angle(self):
        frame = self._logic.read_multi_angle(self.id)
        self._send(frame)

    def move_to(self, angle_deg, speed_dps=180):
        raw_angle = int(angle_deg * 100)
        frame = self._logic.multi_loop_angle_control_2(self.id, raw_angle, speed_dps)
        self._send(frame)

    def calibrate_zero_position(self):
        """Zapisuje obecną pozycję mechaniczną jako 0 stopni w pamięci ROM silnika."""
        print(f"Kalibracja zera dla silnika {self.id}. Zapis do ROM...")
        frame = self._logic.write_current_pos_as_zero(self.id)
        self._send(frame)


    def request_encoder(self):
        """Wysyła zapytanie o stan enkodera i jego offset (Komenda 0x90)[cite: 223, 224]."""
        frame = self._logic.read_encoder(self.id)
        self._send(frame)
    
    def process_feedback(self, data):
        if not data or len(data) < 8:
            return
            
        cmd_byte = data[0]
        
        # Odpowiedź komendy read_multi_angle (0x92)
        if cmd_byte == 0x92:
            sign_byte = b'\xff' if data[7] >= 128 else b'\x00'
            raw_bytes = bytes(data[1:8]) + sign_byte
            raw_angle = struct.unpack('<q', raw_bytes)[0]
            self.current_angle = raw_angle / 100.0
            
        # Odpowiedź komendy read_encoder (0x90)
        elif cmd_byte == 0x90:
            # Rozpakowanie 3 wartości uint16_t (Little Endian format '<H')
            self.encoder_pos = struct.unpack('<H', bytes(data[2:4]))[0]
            self.encoder_raw = struct.unpack('<H', bytes(data[4:6]))[0]
            self.encoder_offset = struct.unpack('<H', bytes(data[6:8]))[0]


class Leg:
    def __init__(self, name, ids, bus_logic, bus_hw):
        self.name = name
        self.hip = Motor(ids[0], bus_logic, bus_hw)
        self.thigh = Motor(ids[1], bus_logic, bus_hw)
        self.calf = Motor(ids[2], bus_logic, bus_hw)
        self.joints = [self.hip, self.thigh, self.calf]

    def enable_all(self):
        for j in self.joints: 
            j.enable()

    def disable_all(self):
        for j in self.joints: 
            j.disable()
    
        # Dodaj to do klasy Leg w swoim kodzie
    def update_joint_angles(self):
        """Odświeża aktualne kąty dla wszystkich stawów w nodze."""
        for joint in self.joints:
            joint.request_angle()
    
        # Krótki czas na odebranie ramek z magistrali
        time.sleep(0.01) 
    
        # Zakładając, że process_feedback jest wywoływany w głównej pętli 
        # lub osobnym wątku nasłuchującym.
        print(f"[{self.name}] Hip: {self.hip.current_angle}°, "
            f"Thigh: {self.thigh.current_angle}°, "
            f"Calf: {self.calf.current_angle}°")

class RobotDog:
    def __init__(self, interface='socketcan', channel='can0'):
        self.bus_hw = can.Bus(interface=interface, channel=channel, bitrate=1000000)
        self.logic = lk_motor_cpp.LKMotorBus()

        # Inicjalizacja słownika nóg robota (np. 12 silników łącznie dla 4 nóg)
        self.legs = {
            "FL": Leg("Front-Left", [1, 2, 3], self.logic, self.bus_hw),
            "FR": Leg("Front-Right", [4, 5, 6], self.logic, self.bus_hw),
            "RL": Leg("Rear-Left", [7, 8, 9], self.logic, self.bus_hw),
            "RR": Leg("Rear-Right", [10, 11, 12], self.logic, self.bus_hw)
        }

    def enable_all(self):
        print("Włączanie silników...")
        for leg in self.legs.values():
            leg.enable_all()
            
    def disable_all(self):
        print("Wyłączanie silników...")
        for leg in self.legs.values():
            leg.disable_all()

    def shutdown(self):
        self.disable_all()
        self.bus_hw.shutdown()

