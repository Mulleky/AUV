cmake_minimum_required(VERSION 3.16)
project(buoyancy_system)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-math7 REQUIRED)

add_library(BuoyancySystem SHARED
  src/BuoyancySystem.cc
)

target_link_libraries(BuoyancySystem
  PRIVATE
    gz-sim8::gz-sim8
    gz-plugin2::gz-plugin2
    gz-math7::gz-math7
)

install(TARGETS BuoyancySystem
  LIBRARY DESTINATION lib
)
