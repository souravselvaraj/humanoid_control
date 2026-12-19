# Unitree G1 hardware interface (M12).
#
# humanoid_hw: message images, checksum, slot map, state decoding, command certification. No SDK, no DDS, no network.
add_library(humanoid_hw src/command_certifier.cpp src/damping_session.cpp src/deployment.cpp src/handover.cpp src/launch_gate.cpp src/posture.cpp src/state_receiver.cpp src/wire.cpp)
target_include_directories(humanoid_hw PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_hw PUBLIC humanoid_common PRIVATE humanoid_warnings)

# The DDS side (Unitree SDK2 with its bundled CycloneDDS). Two libraries on purpose: the observer contains no
# motor-command code, so a program that links only it cannot command motors; the command channel refuses everything but the loopback interface.
if(HC_WITH_SDK2)
  include(${CMAKE_SOURCE_DIR}/cmake/UnitreeSdk2.cmake)
  add_library(humanoid_hw_observer src/low_state_observer.cpp src/publisher_watch.cpp)
  target_link_libraries(humanoid_hw_observer PUBLIC humanoid_hw PRIVATE unitree_sdk2 humanoid_warnings)
  add_library(humanoid_hw_command src/dds_robot_io.cpp src/low_cmd_channel.cpp)
  target_link_libraries(humanoid_hw_command PUBLIC humanoid_hw_observer PRIVATE unitree_sdk2 humanoid_warnings)
  # Ownership (D-073, D-074): the mode query (CheckMode only), a LowCmd listener, the damping-only sender of stage 2a, the
  # launch gate's observations (OwnershipMonitor). Everything that transmits is loopback only without a RobotNetwork/RobotLink.
  add_library(humanoid_hw_ownership src/damping_sender.cpp src/mode_release.cpp src/ownership_dds.cpp src/ownership_monitor.cpp)
  target_link_libraries(humanoid_hw_ownership PUBLIC humanoid_hw_command PRIVATE unitree_sdk2 humanoid_warnings)
  # The simulated motion_switcher service and foreign controller: g1_dds_plant and the tests only, never a program that may
  # command the robot (D-074). Loopback only.
  add_library(humanoid_hw_simulated src/ownership_sim.cpp)
  target_link_libraries(humanoid_hw_simulated PUBLIC humanoid_hw_ownership PRIVATE unitree_sdk2 humanoid_warnings)
  foreach(t humanoid_hw_observer humanoid_hw_command humanoid_hw_ownership humanoid_hw_simulated)  # the SDK's headers are not warning-clean
    target_include_directories(${t} SYSTEM PRIVATE $<TARGET_PROPERTY:unitree_sdk2,INTERFACE_INCLUDE_DIRECTORIES>)
  endforeach()
endif()
# ROBOT BUILD ONLY (D-074): the two functions that make a RobotNetwork and a RobotLink (launch_gate.hpp). No SDK.
if(HC_ROBOT_NETWORK)
  add_library(humanoid_hw_robot_link src/robot_link.cpp)
  target_link_libraries(humanoid_hw_robot_link PUBLIC humanoid_hw PRIVATE humanoid_warnings)
endif()
