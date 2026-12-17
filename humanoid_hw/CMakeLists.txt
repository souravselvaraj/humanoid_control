# Unitree G1 hardware interface (M12).
#
# humanoid_hw: message images, checksum, slot map, state decoding, command certification. No SDK, no DDS, no network.
add_library(humanoid_hw src/command_certifier.cpp src/damping_session.cpp src/deployment.cpp src/state_receiver.cpp src/wire.cpp)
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
  # Ownership (D-073): the mode query (CheckMode only), a LowCmd listener, the damping-only sender of stage 2a, and the simulated
  # motion_switcher service and foreign controller. Everything that transmits is loopback only.
  add_library(humanoid_hw_ownership src/ownership_dds.cpp)
  target_link_libraries(humanoid_hw_ownership PUBLIC humanoid_hw_command PRIVATE unitree_sdk2 humanoid_warnings)
  foreach(t humanoid_hw_observer humanoid_hw_command humanoid_hw_ownership)  # the SDK's headers are not warning-clean
    target_include_directories(${t} SYSTEM PRIVATE $<TARGET_PROPERTY:unitree_sdk2,INTERFACE_INCLUDE_DIRECTORIES>)
  endforeach()
endif()
