set(EXAMPLE_NAME 100-apf)
find_package(yaml-cpp REQUIRED)

if(TARGET yaml-cpp::yaml-cpp)
	set(YAML_CPP_TARGET yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
	set(YAML_CPP_TARGET yaml-cpp)
else()
	set(YAML_CPP_TARGET ${YAML_CPP_LIBRARIES})
endif()

add_executable(${EXAMPLE_NAME} 100-apf-comparison.cpp)
add_executable(100-multi-apf-comparison 100-multi-apf-comparison.cpp)

target_link_libraries(${EXAMPLE_NAME}
	${SAI-PRIMITIVES_LIBRARIES}
	${SAI-PRIMITIVES_EXAMPLES_COMMON_LIBRARIES}
	${YAML_CPP_TARGET}
	)

target_link_libraries(100-multi-apf-comparison
	${SAI-PRIMITIVES_LIBRARIES}
	${SAI-PRIMITIVES_EXAMPLES_COMMON_LIBRARIES}
	${YAML_CPP_TARGET}
	)
