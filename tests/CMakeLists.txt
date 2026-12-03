add_executable(test_multi_task_handler MultiTaskHandlerTests.cpp)

target_include_directories(test_multi_task_handler
	PRIVATE
		${PROJECT_SOURCE_DIR}/ruckig/third_party
)

target_link_libraries(test_multi_task_handler
	${SAI-PRIMITIVES_LIBRARIES}
	${SAI-MODEL_LIBRARIES}
)

add_test(NAME test_multi_task_handler COMMAND test_multi_task_handler)
