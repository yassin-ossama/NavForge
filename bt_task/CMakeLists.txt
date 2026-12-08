cmake_minimum_required(VERSION 3.16)
project(bt_task CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)

add_executable(run_mission src/main.cpp)
target_include_directories(run_mission PRIVATE src)
ament_target_dependencies(run_mission behaviortree_cpp)

# Example plugin: a "real" node that replaces a stub (see SWAP.md)
add_library(example_nodes SHARED examples/example_nodes.cpp)
target_compile_definitions(example_nodes PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(example_nodes behaviortree_cpp)

install(TARGETS run_mission DESTINATION lib/${PROJECT_NAME})
install(TARGETS example_nodes LIBRARY DESTINATION lib)
install(FILES mission.xml models.xml DESTINATION share/${PROJECT_NAME})

ament_package()