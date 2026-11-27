cmake_minimum_required(VERSION 3.8...3.14)
project(remap_plugin_objects)

add_compile_options(-fPIC)

# Global flags
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
ament_auto_find_build_dependencies()
find_package(yaml-cpp REQUIRED)

# label -> ontology class map (no ROS dependency, unit tested)
add_library(${PROJECT_NAME}_class_map STATIC
  src/remap_plugin_objects/class_map.cpp
)
target_include_directories(${PROJECT_NAME}_class_map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(${PROJECT_NAME}_class_map yaml-cpp::yaml-cpp)

# Targets
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/remap_plugin_objects/plugin_objects.cpp
  src/remap_entity/entity.cpp
)

target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}
  ${PROJECT_NAME}_class_map ${OpenCV_LIBRARIES} ${PCL_LIBRARIES})

pluginlib_export_plugin_description_file(remap_plugin_base plugins.xml)

# Testing
if(BUILD_TESTING)
  ament_auto_find_test_dependencies()
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_class_map test/test_class_map.cpp)
  target_link_libraries(test_class_map ${PROJECT_NAME}_class_map)
  target_compile_definitions(test_class_map PRIVATE
    CLASS_MAP_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/class_map.yaml")
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR INSTALL_TO_SHARE config)
