add_executable(protocol_tests protocol_tests.cpp)
target_link_libraries(protocol_tests PRIVATE arm_motor::arm_motor)
add_test(NAME protocol_tests COMMAND protocol_tests)
