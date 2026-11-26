cmake_minimum_required(VERSION 3.8)
project(simulation_worlds)

find_package(ament_cmake REQUIRED)
install(FILES navigation_test.sdf arm_test.sdf DESTINATION share/${PROJECT_NAME}/worlds)
ament_package()