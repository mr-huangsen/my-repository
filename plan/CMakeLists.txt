cmake_minimum_required(VERSION 3.8)
project(plan)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(igv_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(Threads REQUIRED)
find_package(TBB REQUIRED)
find_package(yaml-cpp REQUIRED)

set(OSQP_LIBRARIES "/usr/local/lib/libosqp.so")

include_directories(include)

set(PLAN_DEPENDENCIES
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  igv_msgs
  ament_index_cpp
)

add_library(common STATIC
  common/AABB.cpp
  common/frenet_change.cpp
  common/niit_geometry.cpp
  common/OBB.cpp
  common/path_smoother.cpp
  common/qp_solve.cpp
  common/sample_curves.cpp
)
target_include_directories(common PUBLIC include ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(common ${PLAN_DEPENDENCIES})
target_link_libraries(common spdlog::spdlog Threads::Threads ${OSQP_LIBRARIES})

add_library(lattic_plan STATIC
  plan_type_src/lattic_plan/lattic_plan.cpp
)
target_include_directories(lattic_plan PUBLIC include ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(lattic_plan ${PLAN_DEPENDENCIES})
target_link_libraries(lattic_plan common TBB::tbb)

add_library(emplan STATIC
  plan_type_src/emplan/latplan.cpp
  plan_type_src/emplan/lonplan.cpp
  plan_type_src/emplan/emplan.cpp
)
target_link_libraries(emplan PUBLIC common TBB::tbb)

add_library(ilqr_plan STATIC
  plan_type_src/ilqr/utils.cpp
  plan_type_src/ilqr/cilqr_solver.cpp
)
target_include_directories(ilqr_plan PUBLIC include ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(ilqr_plan ${PLAN_DEPENDENCIES})
target_link_libraries(ilqr_plan common spdlog::spdlog)

add_library(plan_lib STATIC
  src/plan.cpp
  src/datapool.cpp
)
target_include_directories(plan_lib PUBLIC include ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(plan_lib ${PLAN_DEPENDENCIES})
target_link_libraries(plan_lib lattic_plan emplan ilqr_plan tf2::tf2 spdlog::spdlog yaml-cpp::yaml-cpp)

add_executable(plan_node src/main.cpp)
target_compile_definitions(plan_node PRIVATE
  PLAN_PACKAGE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
ament_target_dependencies(plan_node ${PLAN_DEPENDENCIES})
target_link_libraries(plan_node plan_lib spdlog::spdlog)

add_executable(plan_test_node src/test.cpp)
target_compile_definitions(plan_test_node PRIVATE
  PLAN_PACKAGE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
ament_target_dependencies(plan_test_node ${PLAN_DEPENDENCIES})
target_link_libraries(plan_test_node spdlog::spdlog Threads::Threads)

install(DIRECTORY include config launch
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
  common
  lattic_plan
  emplan
  ilqr_plan
  plan_lib
  plan_node
  plan_test_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(emplan_test test/emplan_test.cpp)
  target_link_libraries(emplan_test emplan)
  add_test(NAME emplan_lateral COMMAND emplan_test)
  set_tests_properties(emplan_lateral PROPERTIES TIMEOUT 30)
  add_executable(emplan_node_test test/emplan_node_test.cpp)
  target_link_libraries(emplan_node_test plan_lib)
  add_test(NAME emplan_node COMMAND emplan_node_test --ros-args
    -p plan_config:=${CMAKE_CURRENT_SOURCE_DIR}/config/plan.yaml
    -p algorithm.plan_type:=3 -p emplan.lat.dp.rows:=7 -p emplan.lat.qp.size:=42
    -p algorithm.length:=2.4 -p algorithm.width:=1.6 -p algorithm.height:=0.9
    -p algorithm.wheelbase:=1.6 -p algorithm.lf:=0.6 -p algorithm.lr:=1.0
    -p algorithm.control_cycle:=0.04 -p emplan.lon.steps:=8 -p emplan.lon.target_speed:=2.0)
  set_tests_properties(emplan_node PROPERTIES TIMEOUT 30
    ENVIRONMENT "ROS_DOMAIN_ID=189;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_ros_logs")
  add_executable(spatial_sampling_test test/spatial_sampling_test.cpp)
  target_link_libraries(spatial_sampling_test lattic_plan)
  add_test(NAME spatial_sampling_equivalence COMMAND spatial_sampling_test)
  set_tests_properties(spatial_sampling_equivalence PROPERTIES TIMEOUT 120)
  add_executable(collision_check_test test/collision_check_test.cpp)
  target_link_libraries(collision_check_test lattic_plan)
  add_test(NAME collision_check_slt COMMAND collision_check_test)
  set_tests_properties(collision_check_slt PROPERTIES TIMEOUT 120)
  add_executable(obstacle_motion_test test/obstacle_motion_test.cpp)
  target_link_libraries(obstacle_motion_test plan_lib)
  add_test(NAME obstacle_motion_classification
    COMMAND obstacle_motion_test 0.1 --ros-args
      -p plan_config:=${CMAKE_CURRENT_SOURCE_DIR}/config/plan.yaml
      -p algorithm.obstacle_static_speed_threshold:=0.1)
  add_test(NAME obstacle_motion_threshold_override
    COMMAND obstacle_motion_test 0.25 --ros-args
      -p plan_config:=${CMAKE_CURRENT_SOURCE_DIR}/config/plan.yaml
      -p algorithm.obstacle_static_speed_threshold:=0.25)
  set_tests_properties(obstacle_motion_classification PROPERTIES TIMEOUT 30
    ENVIRONMENT "ROS_DOMAIN_ID=186;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_ros_logs")
  set_tests_properties(obstacle_motion_threshold_override PROPERTIES TIMEOUT 30
    ENVIRONMENT "ROS_DOMAIN_ID=187;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_ros_logs")
  add_executable(vehicle_acceleration_test test/vehicle_acceleration_test.cpp)
  target_link_libraries(vehicle_acceleration_test plan_lib)
  add_test(NAME vehicle_acceleration COMMAND vehicle_acceleration_test --ros-args
    -p plan_config:=${CMAKE_CURRENT_SOURCE_DIR}/config/plan.yaml)
  set_tests_properties(vehicle_acceleration PROPERTIES TIMEOUT 30
    ENVIRONMENT "ROS_DOMAIN_ID=188;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_ros_logs")
endif()

ament_package()
