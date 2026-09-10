cmake_minimum_required(VERSION 3.8)
project(uagv C CXX)

include(CheckIncludeFile)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_C_COMPILER_ID MATCHES "Clang" OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(
    $<$<COMPILE_LANGUAGE:C>:-Wall>
    $<$<COMPILE_LANGUAGE:C>:-Wextra>
    $<$<COMPILE_LANGUAGE:C>:-Wpedantic>
    $<$<COMPILE_LANGUAGE:CXX>:-Wall>
    $<$<COMPILE_LANGUAGE:CXX>:-Wextra>
    $<$<COMPILE_LANGUAGE:CXX>:-Wpedantic>
  )
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(uagv_msgs REQUIRED)

# A lgpio so existe no Raspberry Pi. Procura-se aqui para, mais abaixo,
# poder compilar o pacote na mesma num computador sem hardware.
check_include_file(lgpio.h HAVE_LGPIO_H)
find_library(LGPIO_LIBRARY lgpio)

install(PROGRAMS
  scripts/robot_tcp_bridge.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME robot_tcp_bridge
)

install(PROGRAMS
  scripts/keyboard_teleop.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME keyboard_teleop
)

install(PROGRAMS
  scripts/camera_viewer.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME camera_viewer
)

install(PROGRAMS
  scripts/operator_console.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME operator_console
)

install(PROGRAMS
  scripts/check_uagv_ros.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME check_uagv_ros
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

# Sem lgpio, tudo o resto do pacote compila e so o executavel dos motores
# fica de fora. E o que permite desenvolver e testar a parte ROS 2 fora do
# robo, sem ter de comentar codigo.
if(HAVE_LGPIO_H AND LGPIO_LIBRARY)
  # A camada de hardware fica numa biblioteca C separada, ligada depois ao
  # executavel C++. Assim a parte que toca nos pinos nao se mistura com a
  # parte ROS 2.
  add_library(uagv_motor_hw STATIC
    src/motor_driver/src/motor_hw.c
  )
  target_include_directories(uagv_motor_hw PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/motor_driver/include>
    $<INSTALL_INTERFACE:include>
  )
  target_link_libraries(uagv_motor_hw PUBLIC ${LGPIO_LIBRARY} m)

  add_executable(motor_driver
    src/motor_driver/src/motor_driver.cpp
  )
  target_link_libraries(motor_driver PRIVATE uagv_motor_hw)
  ament_target_dependencies(motor_driver
    geometry_msgs
    nav_msgs
    rclcpp
    tf2_ros
    uagv_msgs
  )

  install(TARGETS
    motor_driver
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(WARNING "lgpio.h/liblgpio not found; skipping UAGV motor hardware executables")
endif()

install(DIRECTORY
  src/motor_driver/include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
