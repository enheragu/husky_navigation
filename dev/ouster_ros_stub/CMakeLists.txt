cmake_minimum_required(VERSION 3.0.2)
project(ouster_ros)
# DEV ONLY: messages-only stub of ouster_ros 0.5.2 for the offline PC workspace. Never part of a robot install.
message(WARNING "ouster_ros: building the DEV-ONLY messages stub (dev/ouster_ros_stub), not the real driver")
find_package(catkin REQUIRED COMPONENTS message_generation)
add_message_files(FILES PacketMsg.msg)
generate_messages()
catkin_package(CATKIN_DEPENDS message_runtime)
