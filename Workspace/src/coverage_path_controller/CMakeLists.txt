 cmake_minimum_required(VERSION 3.8)
project(coverage_path_controller)

# Assicura di avere sempre -std=c++14 o superiore se servisse in futuro
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Pacchetto in Python → usa ament_python
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Installa gli script Python presenti nel pacchetto
ament_python_install_package(${PROJECT_NAME})

# Non abbiamo eseguibili C++ → nessun add_executable
# Gli entry_points sono gestiti tramite setup.py

# Installiamo i file "non-Python"
install(
  DIRECTORY launch resource
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES package.xml
  DESTINATION share/${PROJECT_NAME}
)

# Tests opzionali (quiet)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

