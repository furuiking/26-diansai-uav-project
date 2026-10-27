cmake_minimum_required(VERSION 3.16)

project(diansai26_ground_station LANGUAGES CXX)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Widgets)

qt_add_resources(PROJECT_RESOURCES resources.qrc)

add_executable(dianasai26
    src/main.cpp
    src/mainwindow.cpp
    src/mainwindow.h
    src/rosbridge.cpp
    src/rosbridge.h
    ${PROJECT_RESOURCES}
)

target_link_libraries(dianasai26 PRIVATE Qt6::Widgets)
target_compile_definitions(dianasai26 PRIVATE DIANSAI_WITH_ROS)
ament_target_dependencies(dianasai26 rclcpp std_msgs)

install(TARGETS dianasai26 DESTINATION lib/${PROJECT_NAME})

ament_package()
