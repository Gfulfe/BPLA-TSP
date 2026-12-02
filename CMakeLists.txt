cmake_minimum_required(VERSION 3.16)
project(BPLA_TSP VERSION 2.0.0 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_library(bpla_core src/CsvReader.cpp src/FlightModel.cpp src/Route.cpp src/MissionPlanner.cpp
    src/algorithms/NearestNeighbor.cpp
    src/algorithms/NearestInsertion.cpp src/algorithms/FarthestInsertion.cpp
    src/algorithms/CheapestInsertion.cpp src/algorithms/Regret2Insertion.cpp
    src/algorithms/TwoOpt.cpp src/algorithms/HeldKarp.cpp)
target_include_directories(bpla_core PUBLIC include)
if(MSVC)
 target_compile_options(bpla_core PRIVATE /W4 /permissive-)
else()
 target_compile_options(bpla_core PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_executable(bpla_tsp src/main.cpp)
target_link_libraries(bpla_tsp PRIVATE bpla_core)
enable_testing()
add_executable(bpla_tests tests/test_algorithms.cpp)
target_link_libraries(bpla_tests PRIVATE bpla_core)
add_test(NAME algorithm_tests COMMAND bpla_tests)
