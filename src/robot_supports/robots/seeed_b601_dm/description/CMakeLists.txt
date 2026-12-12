cmake_minimum_required(VERSION 3.8)
project(seeed_b601_dm_description)

find_package(ament_cmake QUIET)

install(DIRECTORY config model DESTINATION share/${PROJECT_NAME})
install(FILES package.xml README.md LICENSE-CERN-OHL-W-2.0.txt DESTINATION share/${PROJECT_NAME})

if(ament_cmake_FOUND)
  ament_package()
endif()
