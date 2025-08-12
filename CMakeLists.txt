cmake_minimum_required(VERSION 3.4...3.18)
project(mCpp)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(MSVC)
  add_compile_options(/W4 /WX)
else()
  add_compile_options(-Wall -Wextra -pedantic)
endif()

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
add_library(mymath src/mymath.cpp src/MapPolygon.cpp include/MapPolygon.hpp src/utils.cpp src/algorithms.cpp src/EnergyCalculator.cpp src/ShortestPathCalculator.cpp include/ShortestPathCalculator.hpp include/custom_types.hpp include/mstsp_solver/Target.h src/mstsp_solver/TargetSet.cpp include/mstsp_solver/TargetSet.h include/mstsp_solver/SolverConfig.h src/mstsp_solver/MstspSolver.cpp include/mstsp_solver/MstspSolver.h include/mstsp_solver/Insertion.h include/SimpleLogger.h include/LoggerRos.h)

# set_target_properties(mymath PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_subdirectory(pybind11)
pybind11_add_module(mCpp src/binder.cpp)
target_link_libraries(mCpp PRIVATE mymath)

find_package(yaml-cpp)

target_include_directories(mymath PUBLIC include ${YAML_CPP_INCLUDE_DIRS})
target_link_libraries(mymath ${YAML_CPP_LIBRARIES})


