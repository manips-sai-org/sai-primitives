cmake_minimum_required(VERSION 3.19)
project(rajagopal_singularity_tuning LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
find_package(Eigen3 REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(SAI-MODEL REQUIRED)
find_package(SAI-URDF REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
get_filename_component(PRIMITIVES_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
find_library(NLOPT_LIBRARY nlopt PATHS "${PRIMITIVES_ROOT}/nlopt/build" REQUIRED NO_DEFAULT_PATH)
# Compile the current controller sources; do not rely on a possibly stale archive.
# All build products stay in this example's build directory.
set(HANDLER_SOURCE "${PRIMITIVES_ROOT}/src/tasks/SingularityHandler.cpp")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${HANDLER_SOURCE}" "${CMAKE_CURRENT_SOURCE_DIR}/prepare_handler.py")
execute_process(COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_SOURCE_DIR}/prepare_handler.py" "${HANDLER_SOURCE}"
  "${CMAKE_CURRENT_BINARY_DIR}/SingularityHandler.cpp"
  COMMAND_ERROR_IS_FATAL ANY)
add_library(rajagopal_controller STATIC
  "${CMAKE_CURRENT_BINARY_DIR}/SingularityHandler.cpp"
  "${PRIMITIVES_ROOT}/src/helper_modules/SaiPrimitivesCommonDefinitions.cpp")
target_include_directories(rajagopal_controller PUBLIC
  "${PRIMITIVES_ROOT}/src" "${PRIMITIVES_ROOT}/src/tasks" "${PRIMITIVES_ROOT}/nlopt/src/api"
  "${PRIMITIVES_ROOT}/nlopt/build"
  ${SAI-MODEL_INCLUDE_DIRS})
target_link_libraries(rajagopal_controller PUBLIC Eigen3::Eigen
  ${SAI-MODEL_LIBRARIES} ${SAI-URDF_LIBRARIES} tinyxml2::tinyxml2 ${NLOPT_LIBRARY})
add_executable(tune_rajagopal tune_rajagopal.cpp)
target_link_libraries(tune_rajagopal PRIVATE rajagopal_controller)
target_compile_definitions(tune_rajagopal PRIVATE RAJAGOPAL_FOLDER="${CMAKE_CURRENT_SOURCE_DIR}")
add_custom_target(validate_rajagopal
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/run_validation.py"
          --binary "$<TARGET_FILE:tune_rajagopal>"
  DEPENDS tune_rajagopal USES_TERMINAL)
