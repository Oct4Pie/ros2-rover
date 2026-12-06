cmake_minimum_required(VERSION 3.22)
project(rover_bringup NONE)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(rover_bringup_tools)

install(DIRECTORY config launch urdf worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/patrol scripts/metrics scripts/sim_sensors DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_tools test/test_tools.py)
  add_launch_test(test/test_navigation.py TIMEOUT 200)
  add_launch_test(test/test_vcan.py TIMEOUT 40)
  add_launch_test(test/test_ekf_node.py TIMEOUT 45)
endif()

ament_package()
