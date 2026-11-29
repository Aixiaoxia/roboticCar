cmake_minimum_required(VERSION 3.8)
project(bunker_bringup)

find_package(ament_cmake REQUIRED)
install(FILES
  ../../launch/bunker_hardware.launch.py
  ../../launch/bunker_extrinsic_calibration.launch.py
  ../../launch/bunker_slam.launch.py
  DESTINATION share/${PROJECT_NAME}/launch
)
ament_package()
