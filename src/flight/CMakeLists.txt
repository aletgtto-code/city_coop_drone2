# 使用 A01 锁定的 Fortress ABI 构建原生物理系统。
cmake_minimum_required(VERSION 3.16)
project(subject2_flight LANGUAGES CXX)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
find_package(ignition-transport11 REQUIRED)
add_library(subject2_flight SHARED flight_system.cc)
target_compile_features(subject2_flight PRIVATE cxx_std_17)
target_compile_options(subject2_flight PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(subject2_flight PRIVATE ignition-gazebo6::ignition-gazebo6
  ignition-plugin1::register ignition-transport11::ignition-transport11)

# A09 摄像头标定场复用 A06 的离线交通时程，独立于双机控制系统。
add_library(subject2_traffic_fixture SHARED traffic_fixture.cc)
target_compile_features(subject2_traffic_fixture PRIVATE cxx_std_17)
target_compile_options(subject2_traffic_fixture PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(subject2_traffic_fixture PRIVATE ignition-gazebo6::ignition-gazebo6
  ignition-plugin1::register)

# A10 隔离夹具读 DART 的真实接触，不参与双机巡航控制。
add_library(subject2_contact_probe SHARED contact_probe.cc)
target_compile_features(subject2_contact_probe PRIVATE cxx_std_17)
target_compile_options(subject2_contact_probe PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(subject2_contact_probe PRIVATE ignition-gazebo6::ignition-gazebo6
  ignition-plugin1::register)
