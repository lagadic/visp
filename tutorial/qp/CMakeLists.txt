cmake_minimum_required(VERSION 3.10)
project(tutorial-qp)

find_package(pinocchio OPTIONAL)
find_package(proxsuite OPTIONAL)
find_package(VISP REQUIRED visp_core visp_gui visp_robot)

if(${pinocchio_FOUND} AND ${proxsuite_FOUND})
add_executable(tutorial-qp-proxsuite tutorial-qp-proxsuite.cpp)
target_link_libraries(tutorial-qp-proxsuite PUBLIC ${VISP_LIBRARIES} proxsuite::proxsuite pinocchio::pinocchio)
target_include_directories(tutorial-qp-proxsuite PUBLIC ${VISP_INCLUDE_DIRS})
if(COMMAND visp_add_dependency)
    visp_add_dependency(tutorial-qp-proxsuite.cpp "tutorials")
  endif()
endif()

list(APPEND tutorial_cpp tutorial-qp-quadprog.cpp)

foreach(cpp ${tutorial_cpp})
  visp_add_target(${cpp})
  if(COMMAND visp_add_dependency)
    visp_add_dependency(${cpp} "tutorials")
  endif()
endforeach()

visp_copy_dir(tutorial-qp-quadprog "${CMAKE_CURRENT_SOURCE_DIR}" urdf)
