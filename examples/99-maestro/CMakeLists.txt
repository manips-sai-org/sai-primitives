set(EXAMPLE_NAME 99-maestro)

add_executable(${EXAMPLE_NAME} ${EXAMPLE_NAME}.cpp)

target_link_libraries(${EXAMPLE_NAME} ${SAI-PRIMITIVES_LIBRARIES}
                      ${SAI-PRIMITIVES_EXAMPLES_COMMON_LIBRARIES})
