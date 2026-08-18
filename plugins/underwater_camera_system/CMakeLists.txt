cmake_minimum_required(VERSION 3.16)
project(underwater_camera_system)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

add_library(UnderwaterCameraSystem SHARED
  src/UnderwaterCameraSystem.cc
)

target_link_libraries(UnderwaterCameraSystem
  PRIVATE
    gz-sim8::gz-sim8
    gz-plugin2::gz-plugin2
    gz-transport13::gz-transport13
    gz-msgs10::gz-msgs10
)

install(TARGETS UnderwaterCameraSystem
  LIBRARY DESTINATION lib
)
