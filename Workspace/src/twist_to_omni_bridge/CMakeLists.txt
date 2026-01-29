# cmake_minimum_required(VERSION 3.8)
# project(twist_to_omni_bridge)

# if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#   add_compile_options(-Wall -Wextra -Wpedantic)
# endif()

# find_package(ament_cmake REQUIRED)
# find_package(rclcpp REQUIRED)
# find_package(geometry_msgs REQUIRED)
# find_package(std_msgs REQUIRED)
# find_package(pi3hat_moteus_int_msgs REQUIRED)

# add_executable(twist_to_omni_bridge_node src/bridge_node.cpp)
# ament_target_dependencies(twist_to_omni_bridge_node
#   rclcpp
#   geometry_msgs
#   std_msgs
#   pi3hat_moteus_int_msgs
# )

# install(TARGETS twist_to_omni_bridge_node
#   DESTINATION lib/${PROJECT_NAME})

# install(DIRECTORY launch
#   DESTINATION share/${PROJECT_NAME})

# ament_package()
cmake_minimum_required(VERSION 3.8)
project(twist_to_omni_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ======================
# Pacchetti necessari
# ======================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(pi3hat_moteus_int_msgs REQUIRED)

# ======================
# Eseguibile
# ======================
add_executable(twist_to_omni_bridge_node src/bridge_node.cpp)

# Dipendenze
ament_target_dependencies(twist_to_omni_bridge_node
  rclcpp
  geometry_msgs
  std_msgs
  std_srvs
  pi3hat_moteus_int_msgs
)

# ======================
# Installazione
# ======================
install(TARGETS twist_to_omni_bridge_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
