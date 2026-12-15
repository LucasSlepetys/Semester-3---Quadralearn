
```
Quadruped_System
├─ docs
│  ├─ module_manuals
│  │  ├─ COORDINATOR.md
│  │  ├─ OBSTACLE_MEMORY.md
│  │  ├─ PC_RPI_TELEOP_COMM.md
│  │  ├─ RPI_PC_WIFI_COMM.md
│  │  ├─ SEARCH_ALGORITHM.md
│  │  └─ VISUALIZER.md
│  └─ ODOMETRY_INTERFACE.md
├─ pyproject.toml
├─ QuadraLearn_ESP32
│  ├─ include
│  │  └─ README
│  ├─ lib
│  │  ├─ Communication
│  │  │  └─ src
│  │  │     ├─ communication.cpp
│  │  │     ├─ communication.h
│  │  │     ├─ internal
│  │  │     │  ├─ locomotion_protocol.cpp
│  │  │     │  ├─ locomotion_protocol.h
│  │  │     │  ├─ luna_protocol.cpp
│  │  │     │  ├─ luna_protocol.h
│  │  │     │  ├─ odometry_protocol.cpp
│  │  │     │  ├─ odometry_protocol.h
│  │  │     │  ├─ sensor_protocol.cpp
│  │  │     │  └─ sensor_protocol.h
│  │  │     ├─ protocol_reply.cpp
│  │  │     ├─ protocol_reply.h
│  │  │     ├─ request_router.cpp
│  │  │     └─ request_router.h
│  │  ├─ Configuration
│  │  │  └─ src
│  │  │     ├─ communication_settings.cpp
│  │  │     ├─ communication_settings.h
│  │  │     ├─ hardware_settings.cpp
│  │  │     ├─ hardware_settings.h
│  │  │     ├─ installed_endpoints.cpp
│  │  │     ├─ installed_endpoints.h
│  │  │     ├─ locomotion_settings.cpp
│  │  │     ├─ locomotion_settings.h
│  │  │     ├─ robot_geometry.cpp
│  │  │     ├─ robot_geometry.h
│  │  │     ├─ servo_configuration.cpp
│  │  │     └─ servo_configuration.h
│  │  ├─ Feedback
│  │  │  └─ src
│  │  │     ├─ internal
│  │  │     │  ├─ feedback_adc.cpp
│  │  │     │  └─ feedback_adc.h
│  │  │     ├─ servo_feedback.cpp
│  │  │     └─ servo_feedback.h
│  │  ├─ Imu
│  │  │  └─ src
│  │  │     ├─ imu.cpp
│  │  │     ├─ imu.h
│  │  │     └─ internal
│  │  │        ├─ bno08x_uart.cpp
│  │  │        ├─ bno08x_uart.h
│  │  │        ├─ imu_port.cpp
│  │  │        └─ imu_port.h
│  │  ├─ Kinematics
│  │  │  └─ src
│  │  │     ├─ coordinate_transform.cpp
│  │  │     ├─ coordinate_transform.h
│  │  │     ├─ forward_kinematics.cpp
│  │  │     ├─ forward_kinematics.h
│  │  │     ├─ internal
│  │  │     │  └─ kinematics_checks.h
│  │  │     ├─ inverse_kinematics.cpp
│  │  │     ├─ inverse_kinematics.h
│  │  │     └─ kinematics_types.h
│  │  ├─ Locomotion
│  │  │  └─ src
│  │  │     ├─ internal
│  │  │     │  ├─ attitude_correction.cpp
│  │  │     │  ├─ attitude_correction.h
│  │  │     │  ├─ crawl_controller.cpp
│  │  │     │  ├─ crawl_controller.h
│  │  │     │  ├─ crawl_plan.cpp
│  │  │     │  ├─ crawl_plan.h
│  │  │     │  ├─ posture_controller.cpp
│  │  │     │  ├─ posture_controller.h
│  │  │     │  ├─ standing_posture.cpp
│  │  │     │  ├─ standing_posture.h
│  │  │     │  ├─ support_shift.cpp
│  │  │     │  ├─ support_shift.h
│  │  │     │  ├─ support_step.cpp
│  │  │     │  └─ support_step.h
│  │  │     ├─ locomotion.cpp
│  │  │     ├─ locomotion.h
│  │  │     ├─ locomotion_trial.h
│  │  │     └─ locomotion_types.h
│  │  ├─ Luna
│  │  │  ├─ INTEGRATION_NOTES.md
│  │  │  └─ src
│  │  │     ├─ internal
│  │  │     │  ├─ luna_projection.cpp
│  │  │     │  ├─ luna_projection.h
│  │  │     │  ├─ luna_servo_hw.cpp
│  │  │     │  ├─ luna_servo_hw.h
│  │  │     │  ├─ tf_luna_uart.cpp
│  │  │     │  └─ tf_luna_uart.h
│  │  │     ├─ luna_service.cpp
│  │  │     ├─ luna_service.h
│  │  │     ├─ luna_settings.h
│  │  │     └─ luna_types.h
│  │  ├─ Odometry
│  │  │  └─ src
│  │  │     ├─ anchor_manager
│  │  │     │  ├─ anchor_manager.cpp
│  │  │     │  └─ anchor_manager.h
│  │  │     ├─ internal
│  │  │     │  ├─ odometry_core_bridge.cpp
│  │  │     │  └─ odometry_core_bridge.h
│  │  │     ├─ math_transforms
│  │  │     │  ├─ math_transforms.cpp
│  │  │     │  └─ math_transforms.h
│  │  │     ├─ odometry.cpp
│  │  │     ├─ odometry.h
│  │  │     ├─ odometry_service.cpp
│  │  │     ├─ odometry_service.h
│  │  │     ├─ odometry_types.h
│  │  │     ├─ position_estimator
│  │  │     │  ├─ position_estimator.cpp
│  │  │     │  └─ position_estimator.h
│  │  │     └─ yaw_estimator
│  │  │        ├─ yaw_estimator.cpp
│  │  │        └─ yaw_estimator.h
│  │  ├─ README
│  │  ├─ RobotTypes
│  │  │  └─ src
│  │  │     └─ robot_types.h
│  │  ├─ ServoOutput
│  │  │  └─ src
│  │  │     ├─ internal
│  │  │     │  ├─ servo_pwm.cpp
│  │  │     │  └─ servo_pwm.h
│  │  │     ├─ servo_output.cpp
│  │  │     └─ servo_output.h
│  │  └─ ServoSupport
│  │     └─ src
│  │        ├─ joint_mapping.cpp
│  │        ├─ joint_mapping.h
│  │        ├─ servo_calibration.cpp
│  │        └─ servo_calibration.h
│  ├─ platformio.ini
│  ├─ src
│  │  ├─ bench
│  │  │  ├─ crawl_test
│  │  │  │  ├─ crawl_test_app.cpp
│  │  │  │  ├─ crawl_test_app.h
│  │  │  │  └─ crawl_test_settings.h
│  │  │  ├─ endpoint_capture
│  │  │  │  ├─ bench_settings.h
│  │  │  │  ├─ bench_timing.cpp
│  │  │  │  ├─ bench_timing.h
│  │  │  │  ├─ endpoint_capture.cpp
│  │  │  │  ├─ endpoint_capture.h
│  │  │  │  ├─ endpoint_capture_app.cpp
│  │  │  │  └─ endpoint_capture_app.h
│  │  │  ├─ imu_test
│  │  │  │  ├─ imu_test_app.cpp
│  │  │  │  ├─ imu_test_app.h
│  │  │  │  └─ imu_test_settings.h
│  │  │  ├─ leg_visualization
│  │  │  │  ├─ leg_visualization_app.cpp
│  │  │  │  ├─ leg_visualization_app.h
│  │  │  │  └─ visualization_settings.h
│  │  │  ├─ main.cpp
│  │  │  ├─ servo_test
│  │  │  │  ├─ servo_test_app.cpp
│  │  │  │  ├─ servo_test_app.h
│  │  │  │  └─ servo_test_settings.h
│  │  │  └─ support_step
│  │  │     ├─ support_step_app.cpp
│  │  │     ├─ support_step_app.h
│  │  │     └─ support_step_settings.h
│  │  └─ robot
│  │     ├─ main.cpp
│  │     ├─ robot_runtime.cpp
│  │     ├─ robot_runtime.h
│  │     ├─ team.cpp
│  │     └─ team.h
│  └─ test
│     ├─ ai_validation
│     │  ├─ ai_attitude_test.cpp
│     │  ├─ ai_capture_test.cpp
│     │  ├─ ai_check_public_headers.ps1
│     │  ├─ ai_crawl_speed_test.cpp
│     │  ├─ ai_crawl_test.cpp
│     │  ├─ ai_feedback_test.cpp
│     │  ├─ ai_forward_kinematics_test.cpp
│     │  ├─ ai_grounded_posture_test.cpp
│     │  ├─ ai_imu_test.cpp
│     │  ├─ ai_joint_mapping_test.cpp
│     │  ├─ ai_kinematics_test.cpp
│     │  ├─ ai_leg_visualization_test.cpp
│     │  ├─ ai_preparation_test.cpp
│     │  ├─ ai_robot_application_test.cpp
│     │  ├─ ai_sensor_protocol_test.cpp
│     │  ├─ ai_sensor_snapshot_stubs.cpp
│     │  ├─ ai_servo_output_test.cpp
│     │  ├─ ai_support_step_test.cpp
│     │  ├─ ai_test_capture.ps1
│     │  ├─ ai_test_crawl.ps1
│     │  ├─ ai_test_feedback.ps1
│     │  ├─ ai_test_imu.ps1
│     │  ├─ ai_test_joint_mapping.ps1
│     │  ├─ ai_test_kinematics.ps1
│     │  ├─ ai_test_leg_visualization.ps1
│     │  ├─ ai_test_preparation.ps1
│     │  ├─ ai_test_servo_output.ps1
│     │  ├─ bench_mocks
│     │  │  ├─ Arduino.h
│     │  │  ├─ esp_system.h
│     │  │  └─ esp_timer.h
│     │  └─ pwm_mocks
│     │     ├─ driver
│     │     │  ├─ gpio.h
│     │     │  └─ mcpwm.h
│     │     ├─ esp_rom_gpio.h
│     │     └─ soc
│     │        ├─ gpio_sig_map.h
│     │        └─ mcpwm_struct.h
│     └─ README
├─ QuadraLearn_PC
│  ├─ pc
│  │  ├─ main.py
│  │  ├─ operator.py
│  │  ├─ point_cloud_visualizer.py
│  │  ├─ telemetry_contracts.py
│  │  ├─ telemetry_receiver.py
│  │  ├─ teleop_sender.py
│  │  └─ __init__.py
│  └─ requirements.txt
├─ QuadraLearn_RPi
│  ├─ hw_tests
│  │  ├─ common.py
│  │  ├─ methodology
│  │  │  ├─ hardware_testing_methodology_overview.md
│  │  │  ├─ stage_1_esp32_link_read_only_sensors.md
│  │  │  ├─ stage_2_esp32_floor_odometry_bring_up.md
│  │  │  ├─ stage_3_rpi_esp32interface_tilt_signs.md
│  │  │  ├─ stage_4_rpi_perception_pc_wifi_telemetry.md
│  │  │  ├─ stage_5_full_read_only_sensor_fusion.md
│  │  │  ├─ stage_6_direct_esp32_walking_odometry_accuracy.md
│  │  │  ├─ stage_7_manualteleoptask_via_systemcoordinator.md
│  │  │  ├─ stage_8_manualgoaltask_via_systemcoordinator.md
│  │  │  └─ stage_9_autonomoussearchtask_arena_integration.md
│  │  ├─ test_01_esp32_link.py
│  │  ├─ test_02_esp32_odometry_floor.py
│  │  ├─ test_03_esp32_interface.py
│  │  ├─ test_04_rpi_perception_wifi.py
│  │  ├─ test_05_sensor_fusion.py
│  │  ├─ test_06_walking_odometry.py
│  │  ├─ test_07_teleop_task.py
│  │  ├─ test_08_manual_goal_task.py
│  │  └─ test_09_autonomous_search_task.py
│  ├─ requirements.txt
│  └─ rpi
│     ├─ config.py
│     ├─ contracts.py
│     ├─ coordinator
│     │  ├─ system_coordinator.py
│     │  ├─ tasks.py
│     │  └─ __init__.py
│     ├─ esp32_comm
│     │  ├─ esp32_interface.py
│     │  ├─ robot_client.py
│     │  ├─ robot_link.py
│     │  └─ __init__.py
│     ├─ main.py
│     ├─ navigation
│     │  ├─ goal_approach.py
│     │  ├─ navigator.py
│     │  ├─ obstacle_avoidance.py
│     │  └─ __init__.py
│     ├─ pc_comm
│     │  ├─ command_server.py
│     │  ├─ telemetry_sender.py
│     │  ├─ teleop_receiver.py
│     │  └─ __init__.py
│     ├─ point_memory
│     │  ├─ point_cloud_memory.py
│     │  └─ __init__.py
│     ├─ sensors
│     │  ├─ camera_interface.py
│     │  └─ __init__.py
│     └─ __init__.py
└─ tests
   ├─ luna
   │  ├─ host_cjson.cpp
   │  ├─ host_cjson.h
   │  ├─ mock_luna_hw.cpp
   │  ├─ test_common.h
   │  ├─ test_luna_projection.cpp
   │  ├─ test_luna_protocol.cpp
   │  ├─ test_luna_service.cpp
   │  └─ test_main.cpp
   ├─ odometry
   │  ├─ test_anchor_manager.cpp
   │  ├─ test_common.h
   │  ├─ test_main.cpp
   │  ├─ test_math_transforms.cpp
   │  ├─ test_odometry_coordinator.cpp
   │  ├─ test_position_estimator.cpp
   │  └─ test_yaw_estimator.cpp
   ├─ pc
   │  └─ test_operator.py
   └─ rpi
      ├─ test_contracts_coordinator.py
      ├─ test_coordinator_integration.py
      ├─ test_coordinator_tasks.py
      ├─ test_esp32_interface.py
      ├─ test_system_coordinator.py
      ├─ test_teleop_comm.py
      └─ __init__.py

```