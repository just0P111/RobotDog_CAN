cmake_minimum_required(VERSION 3.12)
project(RobotPies)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Rozwiązanie dla ostrzeżenia CMP0148: wymusza użycie nowoczesnego FindPython
set(PYBIND11_FINDPYTHON ON)

find_package(pybind11 CONFIG REQUIRED)

# Tworzymy moduł binarny o nazwie 'lk_motor_cpp'
pybind11_add_module(lk_motor_cpp can_config.cpp)