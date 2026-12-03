set(EXAMPLE_NAME 18-panda_singularity)
# create an executable
ADD_EXECUTABLE (${EXAMPLE_NAME} ${EXAMPLE_NAME}.cpp)

# and link the library against the executable
TARGET_LINK_LIBRARIES (${EXAMPLE_NAME}
	${SAI-PRIMITIVES_LIBRARIES}
	${SAI-PRIMITIVES_EXAMPLES_COMMON_LIBRARIES}
	)

find_package(mujoco QUIET)
find_library(GLFW_LIBRARY glfw)
if(mujoco_FOUND AND GLFW_LIBRARY)
	foreach(MUJOCO_EXAMPLE_NAME
			18-panda-singularity-mujoco-type1
			18-panda-singularity-mujoco-type1-start-preview
			18-panda-singularity-mujoco-type2
			18-panda-singularity-mujoco-type2-no-singularity-handling)
		ADD_EXECUTABLE (${MUJOCO_EXAMPLE_NAME} ${MUJOCO_EXAMPLE_NAME}.cpp)
		TARGET_LINK_LIBRARIES (${MUJOCO_EXAMPLE_NAME}
			${SAI-PRIMITIVES_LIBRARIES}
			${SAI-PRIMITIVES_EXAMPLES_COMMON_LIBRARIES}
			mujoco::mujoco
			${GLFW_LIBRARY}
			)
	endforeach()
else()
	message(STATUS "Skipping 18-panda_singularity MuJoCo example: MuJoCo or GLFW was not found")
endif()
