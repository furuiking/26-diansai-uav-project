cmake_minimum_required(VERSION 3.8)
project(car_state_takeoff)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  car_state_takeoff/controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME car_state_takeoff
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
