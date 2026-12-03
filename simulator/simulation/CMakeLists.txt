project(SensorSimulator)

cmake_minimum_required(VERSION 3.13)

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_C_COMPILER gcc)
set(CMAKE_CXX_COMPILER g++)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -m64 -fPIC")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11 -pthread -m64 -fPIC")
set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -m64 -fPIC")

link_directories(${CMAKE_CURRENT_SOURCE_DIR}/${SMART_ACCESS_LIB_FOLDER})

add_executable(simulator
               src/simulator.cpp)

target_include_directories(simulator PUBLIC
                           ../../umrr_ros2_driver/smartmicro/include
                           ../../umrr_ros2_driver/smartmicro/include/umrr9f_t169_automotive_v4_0_0
                           umrr_ros2_driver/smartmicro/include/umrr96_t153_automotive_v1_2_2
                           umrr_ros2_driver/smartmicro/include/umrr9f_t169_automotive_v2_1_1
                           ../../umrr_ros2_driver/smartmicro/include/umrrc1_t193_automotive_v1_0_0)

target_link_libraries(simulator
                      com_lib
                      osal
                      umrr9f_t169_automotivev4.0.0_user_interface
                      umrr96_t153_automotivev1.2.2_user_interface
                      umrr9f_t169_automotivev2.1.1_user_interface
                      umrrc1_t193_automotivev1.0.0_user_interface
                      dl)

install(TARGETS simulator DESTINATION bin)
