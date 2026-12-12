cmake_minimum_required(VERSION 3.8)
project(dm_arm_description)

find_package(ament_cmake QUIET)

install(DIRECTORY config model
  DESTINATION share/${PROJECT_NAME}
  PATTERN "dm_arm.srdf" EXCLUDE
)

# Install the source link target as a regular file without requiring the MoveIt package
install(FILES ../moveit_config/dm_arm_with_gripper/config/DM-Arm.srdf
  DESTINATION share/${PROJECT_NAME}/model/dm_arm/urdf
  RENAME dm_arm.srdf
)

install(FILES package.xml
  DESTINATION share/${PROJECT_NAME}
)

if(ament_cmake_FOUND)
  ament_package()
endif()
