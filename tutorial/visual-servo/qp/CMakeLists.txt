cmake_minimum_required(VERSION 3.10)
project(tutorial-qp)

find_package(pinocchio QUIET)
find_package(proxsuite QUIET)
find_package(Eigen3 QUIET)
find_package(VISP REQUIRED visp_core visp_gui visp_robot)

if(${pinocchio_FOUND} AND ${proxsuite_FOUND})
  add_executable(tutorial-qp-proxsuite tutorial-qp-proxsuite.cpp)
  set_target_properties(Eigen3::Eigen PROPERTIES SYSTEM TRUE)
  set_target_properties(proxsuite::proxsuite PROPERTIES SYSTEM TRUE)
  set_target_properties(pinocchio::pinocchio PROPERTIES SYSTEM TRUE)
  target_include_directories(tutorial-qp-proxsuite SYSTEM PUBLIC ${VISP_INCLUDE_DIRS})
  target_link_libraries(tutorial-qp-proxsuite PUBLIC ${VISP_LIBRARIES} proxsuite::proxsuite pinocchio::pinocchio)
  vp_set_source_file_compile_flag(tutorial-qp-proxsuite.cpp -Wno-strict-overflow) # warnings due to eigen3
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
