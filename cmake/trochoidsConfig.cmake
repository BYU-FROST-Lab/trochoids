# Link to trochoids::trochoids
include("${CMAKE_CURRENT_LIST_DIR}/trochoidsTargets.cmake")

# ROS 1 packages use these, through catkin_LIBRARIES and catkin_INCLUDE_DIRS
set(trochoids_LIBRARIES trochoids::trochoids)
get_target_property(trochoids_INCLUDE_DIRS trochoids::trochoids INTERFACE_INCLUDE_DIRECTORIES)
set(trochoids_FOUND_CATKIN_PROJECT TRUE)

# ROS 2 Lyrical links this in the packages that it creates
set(trochoids_TARGETS trochoids::trochoids)
