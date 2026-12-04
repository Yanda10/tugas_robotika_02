cmake_minimum_required(VERSION 3.8)
project(lf_sim)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)

include_directories(include)

# 1. Plugin Gazebo: sensor IR kustom
add_library(ir_array_plugin SHARED src/ir_array_plugin.cpp)
ament_target_dependencies(ir_array_plugin rclcpp std_msgs gazebo_dev gazebo_ros)

# 2. Node kontroler PID
add_executable(line_follower_node src/line_follower_node.cpp)
ament_target_dependencies(line_follower_node rclcpp std_msgs geometry_msgs)

# 3. Generator tekstur lantai (dijalankan otomatis saat build)
add_executable(track_texture_gen src/track_texture_gen.cpp)
# Satu tekstur per lintasan berbasis track.txt: <model> <nama_png>
function(make_track_texture model png_name)
  set(txt ${CMAKE_CURRENT_SOURCE_DIR}/models/${model}/track.txt)
  set(png ${CMAKE_CURRENT_BINARY_DIR}/${model}/${png_name})
  add_custom_command(
    OUTPUT ${png}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/${model}
    COMMAND track_texture_gen ${txt} ${png}
    DEPENDS track_texture_gen ${txt}
    COMMENT "Membuat tekstur ${model} dari track.txt")
  add_custom_target(texture_${model} ALL DEPENDS ${png})
  install(FILES ${png} DESTINATION share/${PROJECT_NAME}/models/${model}/materials/textures)
endfunction()
make_track_texture(lf_track track.png)
make_track_texture(compact_track compact_track.png)

install(TARGETS ir_array_plugin LIBRARY DESTINATION lib)
install(TARGETS line_follower_node track_texture_gen DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch urdf worlds config models meshes DESTINATION share/${PROJECT_NAME})

ament_package()
