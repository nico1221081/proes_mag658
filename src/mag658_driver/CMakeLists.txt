cmake_minimum_required(VERSION 3.8)
project(mag658_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mag658_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(mag658_node src/mag658_node.cpp)
target_include_directories(mag658_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(mag658_node rclcpp mag658_msgs std_srvs)

# Segundo executavel, com os contadores de diagnostico. Nunca corre ao mesmo
# tempo que o mag658_node: usam o mesmo nome de node e a mesma porta serie.
add_executable(mag658_coms_analysis src/mag658_coms_analysis.cpp)
target_include_directories(mag658_coms_analysis PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(mag658_coms_analysis rclcpp mag658_msgs std_srvs)

install(
  TARGETS
    mag658_node
    mag658_coms_analysis
  DESTINATION lib/${PROJECT_NAME}
)

# Scripts de apoio aos ensaios. Ficam instalados para poderem ser chamados
# com `ros2 run mag658_driver ...` em vez de pelo caminho do ficheiro.
install(
  PROGRAMS
    scripts/run_mag658_freq_sweep.py
    scripts/record_mag658_csv.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
