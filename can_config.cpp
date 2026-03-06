#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <cstdint>
#include <vector>
#include <cstring>

namespace py = pybind11;

struct CANFrame {
    uint32_t id;
    uint8_t dlc;
    uint8_t data[8];
};

class LKMotorBus {
public:
    LKMotorBus() {}

    std::uint32_t get_motor_id(uint8_t motor_id) {
        return 0x140 + motor_id;
    }

    CANFrame motor_off(uint8_t motor_id) {
        CANFrame frame;
        frame.id = get_motor_id(motor_id);
        frame.dlc = 8;
        std::memset(frame.data, 0, 8);
        frame.data[0] = 0x80;
        return frame;
    }

    CANFrame motor_on(uint8_t motor_id) {
        CANFrame frame;
        frame.id = get_motor_id(motor_id);
        frame.dlc = 8;
        std::memset(frame.data, 0, 8);
        frame.data[0] = 0x88;
        return frame;
    }

    CANFrame multi_loop_angle_control_2(uint8_t motor_id, int32_t angleControl, uint16_t maxSpeed) {
        CANFrame frame;
        frame.id = get_motor_id(motor_id); 
        frame.dlc = 8;
        std::memset(frame.data, 0, 8);
        frame.data[0] = 0xA4; 
        std::memcpy(&frame.data[2], &maxSpeed, sizeof(uint16_t));
        std::memcpy(&frame.data[4], &angleControl, sizeof(int32_t));
        return frame;
    }

    CANFrame read_multi_angle(uint8_t motor_id) {
        CANFrame frame;
        frame.id = get_motor_id(motor_id);
        frame.dlc = 8;
        std::memset(frame.data, 0, 8);
        frame.data[0] = 0x92; 
        return frame;
    }  

    CANFrame write_current_pos_as_zero(uint8_t motor_id) {
        CANFrame frame;
        frame.id = get_motor_id(motor_id);
        frame.dlc = 8;
        std::memset(frame.data, 0, 8);
        frame.data[0] = 0x19; 
        return frame;
    }
    // 18. Read encoder command (1 frame) [cite: 223, 224]
    CANFrame read_encoder(uint8_t motor_id) {
        CANFrame frame;
        frame.id = get_motor_id(motor_id);
        frame.dlc = 8;
        std::memset(frame.data, 0, 8);
        frame.data[0] = 0x90; // Bajt komendy [cite: 225]
        return frame;
    }
};

PYBIND11_MODULE(lk_motor_cpp, m) {
    py::class_<CANFrame>(m, "CANFrame")
        .def_readonly("id", &CANFrame::id)
        .def_readonly("dlc", &CANFrame::dlc)
        .def_property_readonly("data", [](const CANFrame &af) {
            return std::vector<std::uint8_t>(af.data, af.data + 8);
        });

py::class_<LKMotorBus>(m, "LKMotorBus")
        .def(py::init<>())
        .def("motor_off", &LKMotorBus::motor_off)
        .def("motor_on", &LKMotorBus::motor_on)
        .def("multi_loop_angle_control_2", &LKMotorBus::multi_loop_angle_control_2)
        .def("read_multi_angle", &LKMotorBus::read_multi_angle)
        .def("write_current_pos_as_zero", &LKMotorBus::write_current_pos_as_zero)
        .def("read_encoder", &LKMotorBus::read_encoder); // Dodana rejestracja 0x90
}