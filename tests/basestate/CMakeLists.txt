add_executable(BaseStateTest BaseStateTest.cc)
target_link_libraries(BaseStateTest
  GTest::gtest_main
  gz-sim::gz-sim
  gz-plugin::gz-plugin
  YARP::YARP_dev
  YARP::YARP_os
  YARP::YARP_init
  YARP::YARP_sig
  gz-sim-yarp-device-registry
  gz-sim-yarp-commons
  test-helpers
)
target_include_directories(BaseStateTest PRIVATE
  $<TARGET_PROPERTY:gz-sim-yarp-basestate-system,INTERFACE_INCLUDE_DIRECTORIES>)
add_dependencies(BaseStateTest gz-sim-yarp-basestate-system gz-sim-yarp-robotinterface-system)
add_test(NAME BaseStateTest
         COMMAND BaseStateTest
         ENVIRONMENT "YARP_PORT_PREFIX=BaseStateTest_${CMAKE_RANDOM_UUID}")

set_tests_properties(BaseStateTest PROPERTIES
  ENVIRONMENT "GZ_SIM_SYSTEM_PLUGIN_PATH=$<TARGET_FILE_DIR:gz-sim-yarp-basestate-system>"
  ENVIRONMENT_MODIFICATION "GZ_SIM_RESOURCE_PATH=path_list_append:${CMAKE_CURRENT_SOURCE_DIR}"
)

target_compile_definitions(BaseStateTest PRIVATE CMAKE_CURRENT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
