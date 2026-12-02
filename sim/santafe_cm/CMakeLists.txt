cmake_minimum_required(VERSION 3.16)
project(santafe_shift_sim LANGUAGES CXX)

add_library(santafe_strategy strategy.cpp)
target_compile_features(santafe_strategy PUBLIC cxx_std_17)
set_target_properties(santafe_strategy PROPERTIES CXX_EXTENSIONS OFF)

add_executable(santafe_shift_sim main.cpp)
add_library(santafe_vehicle vehicle.cpp drive.cpp)
target_link_libraries(santafe_vehicle PUBLIC santafe_strategy)
target_link_libraries(santafe_shift_sim PRIVATE santafe_vehicle)

include(CTest)
if(BUILD_TESTING)
    add_executable(santafe_shift_test strategy_test.cpp)
    target_link_libraries(santafe_shift_test PRIVATE santafe_strategy)
    add_test(NAME santafe_shift_strategy COMMAND santafe_shift_test)

    add_executable(santafe_vehicle_test vehicle_test.cpp)
    target_link_libraries(santafe_vehicle_test PRIVATE santafe_vehicle)
    add_test(NAME santafe_vehicle_dynamics COMMAND santafe_vehicle_test)
endif()
