cmake_minimum_required(VERSION 3.8)
project(seeed_b601_dm_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch scripts DESTINATION share/${PROJECT_NAME}
        PATTERN "__pycache__" EXCLUDE)
ament_package()
