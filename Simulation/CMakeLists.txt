cmake_minimum_required(VERSION 3.10.2)
project(FiveBarConstraintPlugin)

find_package(gz-sim REQUIRED)
find_package(gz-plugin REQUIRED)
find_package(gz-math REQUIRED)

add_library(FiveBarConstraintPlugin SHARED FiveBarConstraintPlugin.cc)
target_link_libraries(FiveBarConstraintPlugin
  PUBLIC
    gz-sim::gz-sim
    gz-plugin::gz-plugin
    gz-math::gz-math
)
