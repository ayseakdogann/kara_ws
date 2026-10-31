cmake_minimum_required(VERSION 3.8)
project(km_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
# lib/<paket> altına kurulan programlar "ros2 run km_bringup <ad>" ile çalışır.
install(PROGRAMS scripts/record_bag.sh scripts/replay_bag.sh scripts/ekf_compare.py
  scripts/make_waypoints.py scripts/log_ozet.sh
  DESTINATION lib/${PROJECT_NAME})
ament_package()