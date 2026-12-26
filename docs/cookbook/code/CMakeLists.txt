# Motion cookbook demos. Every chapter's numbers are printed and checked by one program here.
#
#   ./run_all.sh                      # configure, build, run all demos, then draw the figures
#
# Dependencies: Eigen 3, and for the arm and legged chapters roboplan + Pinocchio (C++ libraries shipped in the
# PyPI wheels: `pip install roboplan`; point ROBOPLAN_PREFIX at <site-packages>/cmeel.prefix).
cmake_minimum_required(VERSION 3.22)
project(motion_cookbook CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Where the roboplan / Pinocchio C++ libraries live (the cmeel prefix of a `pip install roboplan`).
set(_rp_default "$ENV{HOME}/.venv-roboplan/lib/python3.12/site-packages/cmeel.prefix")
if(DEFINED ENV{ROBOPLAN_PREFIX})
  set(_rp_default "$ENV{ROBOPLAN_PREFIX}")
endif()
set(ROBOPLAN_PREFIX "${_rp_default}" CACHE PATH "cmeel prefix with roboplan and Pinocchio")
if(EXISTS "${ROBOPLAN_PREFIX}")
  list(PREPEND CMAKE_PREFIX_PATH "${ROBOPLAN_PREFIX}")
  set(CMAKE_BUILD_RPATH "${ROBOPLAN_PREFIX}/lib")
  # DT_RPATH (not RUNPATH) so that the wheel's own libraries also find their dependencies (urdfdom, coal, ...)
  add_link_options(-Wl,--disable-new-dtags)
endif()

# Sanitizers: -DMC_SANITIZE="address;undefined" (or thread). Use a separate build folder: ./run_all.sh --sanitize
set(MC_SANITIZE "" CACHE STRING "Sanitizers to build with, e.g. address;undefined")
if(MC_SANITIZE)
  string(REPLACE ";" "," _san "${MC_SANITIZE}")
  add_compile_options(-fsanitize=${_san} -fno-omit-frame-pointer -fno-sanitize-recover=all -g -O1)
  add_link_options(-fsanitize=${_san})
  add_compile_definitions(MC_SANITIZED=1)
  if("address" IN_LIST MC_SANITIZE)
    # Eigen assumes glibc's malloc is 16-byte aligned except when __SANITIZE_ADDRESS__ is defined; then it switches
    # to its own offset allocator, and a matrix allocated in the (uninstrumented) Pinocchio library is freed with the
    # wrong function: a false heap-buffer-overflow in ~Model. ASan's malloc is 16-byte aligned too, so keep the ABI.
    add_compile_definitions(EIGEN_MALLOC_ALREADY_ALIGNED=1)
  endif()
  message(STATUS "motion cookbook: sanitizers ${_san}")
endif()
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(pinocchio QUIET)
find_package(roboplan_core QUIET)
find_package(roboplan_rrt QUIET)
find_package(roboplan_simple_ik QUIET)
find_package(roboplan_toppra QUIET)
find_package(roboplan_example_models QUIET)
find_package(qpOASES QUIET)

add_library(mc INTERFACE)
target_include_directories(mc INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(mc INTERFACE Eigen3::Eigen)
target_compile_definitions(mc INTERFACE MC_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
                           # robot models of chapters 28-29 (pip install example-robot-data; EXAMPLE_ROBOT_DATA overrides)
                           MC_ERD_DIR="${ROBOPLAN_PREFIX}/share/example-robot-data/robots")
target_compile_options(mc INTERFACE -Wall -Wextra -Wno-unused-parameter -Wno-cpp)

# Demos that need only Eigen
file(GLOB PLAIN_DEMOS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/plain/ch*.cpp)
foreach(src ${PLAIN_DEMOS})
  get_filename_component(name ${src} NAME_WE)
  add_executable(${name} ${src})
  target_link_libraries(${name} PRIVATE mc)
endforeach()

# Demos on Pinocchio only (rigid-body dynamics, legged robots: ANYmal, Go2, G1)
file(GLOB PIN_DEMOS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/pinocchio/ch*.cpp)
if(pinocchio_FOUND)
  foreach(src ${PIN_DEMOS})
    get_filename_component(name ${src} NAME_WE)
    add_executable(${name} ${src})
    target_link_libraries(${name} PRIVATE mc pinocchio::pinocchio)
    if(qpOASES_FOUND)
      target_include_directories(${name} PRIVATE ${qpOASES_INCLUDE_DIR})
      target_link_libraries(${name} PRIVATE ${qpOASES_LIBRARY})
      target_compile_definitions(${name} PRIVATE MC_HAVE_QPOASES=1)
    endif()
  endforeach()
else()
  message(WARNING "Pinocchio not found: skipping ${PIN_DEMOS}")
endif()

# gym-electric-motor's header-only C++ core (./tools/get_gem.sh): joint motors from datasheets, FOC, joint bench
set(_gem_default "${CMAKE_CURRENT_SOURCE_DIR}/out/gem/cpp/include")
if(DEFINED ENV{GEM_CPP_DIR})
  set(_gem_default "$ENV{GEM_CPP_DIR}")
endif()
set(GEM_CPP_DIR "${_gem_default}" CACHE PATH "include folder of the gym-electric-motor C++ core")
if(EXISTS "${GEM_CPP_DIR}/gem/identify.hpp")
  message(STATUS "motion cookbook: gym-electric-motor C++ core at ${GEM_CPP_DIR}")
  set(MC_HAVE_GEM ON)
else()
  message(STATUS "motion cookbook: gym-electric-motor C++ core not found (./tools/get_gem.sh); ch27 skips the motor part")
  set(MC_HAVE_GEM OFF)
endif()

# Demos on roboplan (UR5 scene, RRT, IK, TOPP-RA)
file(GLOB RP_DEMOS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/roboplan/ch*.cpp)
if(roboplan_core_FOUND AND roboplan_rrt_FOUND)
  foreach(src ${RP_DEMOS})
    get_filename_component(name ${src} NAME_WE)
    add_executable(${name} ${src})
    target_link_libraries(${name} PRIVATE mc pinocchio::pinocchio roboplan::roboplan
                          roboplan_rrt::roboplan_rrt roboplan_simple_ik::roboplan_simple_ik
                          roboplan_toppra::roboplan_toppra roboplan_example_models::roboplan_example_models)
    if(MC_HAVE_GEM)
      target_include_directories(${name} SYSTEM PRIVATE ${GEM_CPP_DIR})
      target_compile_definitions(${name} PRIVATE MC_HAVE_GEM=1)
    endif()
  endforeach()
  # Benchmarks and reproductions (longer; built, not run by run_all.sh): see ../benchmark/REPORT.md
  file(GLOB RP_BENCH CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/bench/*.cpp)
  foreach(src ${RP_BENCH})
    get_filename_component(name ${src} NAME_WE)
    add_executable(${name} ${src})
    target_link_libraries(${name} PRIVATE mc pinocchio::pinocchio roboplan::roboplan roboplan_rrt::roboplan_rrt
                          roboplan_simple_ik::roboplan_simple_ik roboplan_toppra::roboplan_toppra
                          roboplan_example_models::roboplan_example_models)
  endforeach()
else()
  message(WARNING "roboplan not found: skipping ${RP_DEMOS}")
endif()
