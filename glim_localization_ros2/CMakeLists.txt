cmake_minimum_required(VERSION 3.22)
project(glim_localization_ros2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(glim_localization REQUIRED)
find_package(glim_localization_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(glim REQUIRED)

if(NOT TARGET glim_localization::glim_localization)
  message(FATAL_ERROR "glim_localization::glim_localization target was not exported")
endif()

# LocalizationPublisher, EstimateBridge (glim::EstimationFrame to the publisher), MapPublisher (~/map) and
# ImuRateOdometry (~/odometry_imu, odom->base at IMU rate), shared by R1 and R2
add_library(localization_publisher SHARED src/localization_publisher.cpp src/estimate_bridge.cpp src/map_publisher.cpp
  src/local_map_publisher.cpp src/imu_rate_odometry.cpp src/stage_trace.cpp src/preprocess_probe.cpp)
target_compile_options(localization_publisher PRIVATE -Wall -Wextra)
target_include_directories(localization_publisher PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(localization_publisher PUBLIC
  glim_localization::glim_localization
  glim::glim
  Eigen3::Eigen
  ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${glim_localization_msgs_TARGETS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  tf2_ros::tf2_ros
)

# R1: loaded by glim_rosnode / glim_rosbag with dlopen, so the file name is fixed (see config/r1/config_ros.json).
add_library(glim_localization_extension MODULE src/localization_extension.cpp)
target_compile_options(glim_localization_extension PRIVATE -Wall -Wextra)
target_link_libraries(glim_localization_extension PRIVATE localization_publisher glim::glim)
set_target_properties(glim_localization_extension PROPERTIES PREFIX "lib" SUFFIX ".so")

# R2: the lifecycle node, as a component and as the executable glim_localization_node
add_library(localization_node SHARED src/localization_node.cpp)
target_compile_options(localization_node PRIVATE -Wall -Wextra)
target_link_libraries(localization_node PRIVATE
  localization_publisher
  glim::glim
  ament_index_cpp::ament_index_cpp
  ${lifecycle_msgs_TARGETS}
  rclcpp_components::component
  rclcpp_lifecycle::rclcpp_lifecycle
  ${sensor_msgs_TARGETS}
  ${std_srvs_TARGETS}
)
rclcpp_components_register_node(localization_node
  PLUGIN "glim_localization_ros2::LocalizationNode"
  EXECUTABLE glim_localization_node)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY rviz/ DESTINATION share/${PROJECT_NAME}/rviz)
install(TARGETS glim_localization_extension LIBRARY DESTINATION lib)
install(TARGETS localization_node
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS localization_publisher
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  # ROS 2 code style (CONTRIBUTING.md): the linters of ament_lint_common (uncrustify, cpplint, cppcheck,
  # lint_cmake, xmllint, flake8, pep257, copyright) on every file of the package. Their tests run at
  # ament_package().
  find_package(ament_lint_auto REQUIRED)
  # src/localization_node.cpp is derived from glim_ros2 and starts with its provenance lines (CLAUDE.md),
  # which are up to 150 columns long and must stay unchanged. cpplint checks that file in a test of its
  # own (cpplint_derived) with a line length of 150, so the rest of the file keeps a limit; the other
  # linters check it as usual.
  set(ament_cmake_cpplint_ADDITIONAL_EXCLUDE src/localization_node.cpp)
  ament_lint_auto_find_test_dependencies()
  ament_cpplint(src/localization_node.cpp TESTNAME cpplint_derived MAX_LINE_LENGTH 150)

  find_package(ament_cmake_gtest REQUIRED)
  # ROS isolation for parallel tests (colcon test passes ctest -j): each test that uses ROS runs through
  # run_test_isolated.py, which reserves a free ROS_DOMAIN_ID (1 to 100) for the time of the test. Unset
  # ROS_DOMAIN_ID before the tests (scripts/test_colcon.sh does), or every test shares the one that is set.
  find_package(ament_cmake_ros REQUIRED)
  set(ros_isolated_runner "${ament_cmake_ros_DIR}/run_test_isolated.py")

  # Keep DDS discovery on this host: tests in other containers on one network must not meet.
  ament_add_ros_isolated_gtest(test_message_constants test/test_message_constants.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_message_constants localization_publisher)

  ament_add_ros_isolated_gtest(test_localization_publisher test/test_localization_publisher.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_localization_publisher localization_publisher)

  ament_add_ros_isolated_gtest(test_imu_rate_odometry test/test_imu_rate_odometry.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_imu_rate_odometry localization_publisher)

  ament_add_ros_isolated_gtest(test_map_publisher test/test_map_publisher.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_map_publisher localization_publisher)

  ament_add_ros_isolated_gtest(test_local_map_publisher test/test_local_map_publisher.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_local_map_publisher localization_publisher)

  # Test-only: the measurement harness of ~/map and ~/local_map (docs/progress/2026-12-07-local-map-harness.md), not
  # installed, and its tests (the route, the status parser and a smoke run of both processes)
  add_executable(local_map_measure test/local_map_measure.cpp)
  target_compile_options(local_map_measure PRIVATE -Wall -Wextra)
  target_link_libraries(local_map_measure PRIVATE localization_publisher)
  ament_add_ros_isolated_gtest(test_local_map_measure test/test_local_map_measure.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_local_map_measure localization_publisher)
  target_include_directories(test_local_map_measure PRIVATE test)
  target_compile_definitions(test_local_map_measure PRIVATE LOCAL_MAP_MEASURE_EXE="$<TARGET_FILE:local_map_measure>"
    LOCAL_MAP_MEASURE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config")
  add_dependencies(test_local_map_measure local_map_measure)

  # One localization per process: the process claim and the static slots of EstimateBridge
  ament_add_ros_isolated_gtest(test_estimate_bridge test/test_estimate_bridge.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_estimate_bridge localization_publisher)

  # No ROS spin: the gyro buffer of the R1 extension is plain C++
  ament_add_gtest(test_gyro_buffer test/test_gyro_buffer.cpp)
  target_link_libraries(test_gyro_buffer Eigen3::Eigen)
  target_include_directories(test_gyro_buffer PRIVATE include)

  # No ROS: the acceleration unit that R1 and R2 detect like GlimROS
  ament_add_gtest(test_imu_scale test/test_imu_scale.cpp)
  target_include_directories(test_imu_scale PRIVATE include)

  # No ROS: the online check of a late initial pose (R2)
  ament_add_gtest(test_init_pose_delay test/test_init_pose_delay.cpp)
  target_include_directories(test_init_pose_delay PRIVATE include)

  # No ROS: the check of an initial pose against the received IMU data (R1)
  ament_add_gtest(test_init_pose_lead test/test_init_pose_lead.cpp)
  target_link_libraries(test_init_pose_lead Eigen3::Eigen)
  target_include_directories(test_init_pose_lead PRIVATE include)

  # The opt-in stage trace of the R2 node (#272). It uses no ROS graph, but links the publisher library
  ament_add_ros_isolated_gtest(test_stage_trace test/test_stage_trace.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_stage_trace localization_publisher)

  # The probe of the preprocessing steps for the stage trace (#324): GLIM's preprocessor on a
  # synthetic cloud, with the shared R1/R2 preprocessing config
  ament_add_ros_isolated_gtest(test_preprocess_probe test/test_preprocess_probe.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_preprocess_probe localization_publisher)
  target_compile_definitions(test_preprocess_probe PRIVATE
    GLIM_LOCALIZATION_ROS2_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config/r2")

  # No ROS: the receipt times of the queued clouds (pose_age)
  ament_add_gtest(test_receive_times test/test_receive_times.cpp)
  target_include_directories(test_receive_times PRIVATE include)

  # No ROS: when the R2 node warns that its point cloud subscription receives nothing
  ament_add_gtest(test_points_qos_watch test/test_points_qos_watch.cpp)
  target_include_directories(test_points_qos_watch PRIVATE include)

  # No ROS: when the R2 node warns that it loses point clouds (#184)
  ament_add_gtest(test_missing_cloud_watch test/test_missing_cloud_watch.cpp)
  target_include_directories(test_missing_cloud_watch PRIVATE include)

  # No ROS: the state of the /diagnostics entry of ~/relocalize (R2)
  ament_add_gtest(test_relocalize_report test/test_relocalize_report.cpp)
  target_include_directories(test_relocalize_report PRIVATE include)

  # The state of the /diagnostics entry of the received clouds (R2). It uses no ROS, but runs through the
  # isolated runner like any test that scripts/test_colcon.sh does not list as no_ros_tests.
  ament_add_ros_isolated_gtest(test_input_report test/test_input_report.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_include_directories(test_input_report PRIVATE include)

  # No ROS graph: nav_msgs/Odometry to a wheel odometry sample (R1, R2)
  ament_add_gtest(test_wheel_odom_input test/test_wheel_odom_input.cpp)
  target_link_libraries(test_wheel_odom_input Eigen3::Eigen ${nav_msgs_TARGETS})
  target_include_directories(test_wheel_odom_input PRIVATE include)

  # No node: the live parameter file differs from the default one only in max_queued_frames. Through the
  # isolated runner like the other Python tests (scripts/test_colcon.sh lists only gtests as no_ros_tests).
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_param_files test/test_param_files.py RUNNER "${ros_isolated_runner}"
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)

  # Test-only: the consumer of map->odom of test_r2_tf_consumer (a tf2 buffer, a time-0 lookup and a message
  # filter, next to the R2 node). Installed with the package so that the launch test finds it like the node.
  find_package(tf2_geometry_msgs REQUIRED)
  add_executable(tf_consumer_probe test/tf_consumer_probe.cpp)
  target_compile_options(tf_consumer_probe PRIVATE -Wall -Wextra)
  target_link_libraries(tf_consumer_probe PRIVATE
    Eigen3::Eigen
    ${diagnostic_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    tf2_ros::tf2_ros
    tf2_geometry_msgs::tf2_geometry_msgs
  )
  install(TARGETS tf_consumer_probe RUNTIME DESTINATION lib/${PROJECT_NAME})

  # End to end over synthetic bags. They need the datasets made by scripts/test_colcon.sh (see the tests).
  # Jazzy has no isolated launch test helper; add_launch_test passes RUNNER on to ament_add_test.
  find_package(launch_testing_ament_cmake REQUIRED)
  # test_launch_*: the installed launch files (launch/), headless (rviz:=false)
  foreach(launch_test test_r1_extension test_r1_initialpose_lead test_r2_node test_r2_imu_gap test_r2_wheel_odom
      test_r2_time_offset test_r2_pose_age_offset test_r2_input_queue test_r2_relocalize_ignored test_r2_input_report
      test_r2_single_instance test_r2_points_qos_warning test_r2_tf_consumer test_r2_ekf test_r2_costmap
      test_r2_odometry_imu test_r1_odometry_imu_live
      test_launch_r1 test_launch_r1_live test_launch_r2 test_launch_r2_local_map
      test_launch_r2_component test_launch_r2_component_mt)
    add_launch_test(test/${launch_test}.py TIMEOUT 300 RUNNER "${ros_isolated_runner}"
      ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  endforeach()
  # Live (wall clock): each ~/odometry_imu sample is predicted from the newest correction, so its error grows when
  # GLIM's frames are late. It passed the bound in CI under ctest -j, and under CPU load the corrections lagged by up
  # to 1.9 s (docs/progress/2026-12-05-odometry-imu-live-serial.md). Run alone; the bound is not changed.
  set_tests_properties(test_test_r1_odometry_imu_live.py PROPERTIES RUN_SERIAL TRUE)
  # R2 on sim time: the bag player sets /clock at wall-clock rate, so a frame processed late under ctest -j still
  # lengthens the ~/odometry_imu horizon and leaves the post-dated map->odom behind the probe's odom->base. Both
  # failed their bounds on amd64 CI under load (docs/progress/2026-12-08-r2-timing-tests-serial.md). Run alone; the
  # bounds are not changed.
  set_tests_properties(test_test_r2_odometry_imu.py test_test_r2_tf_consumer.py PROPERTIES RUN_SERIAL TRUE)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  glim glim_localization glim_localization_msgs diagnostic_msgs geometry_msgs nav_msgs rclcpp sensor_msgs tf2_ros Eigen3)
ament_package()
