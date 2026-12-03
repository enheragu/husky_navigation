cmake_minimum_required(VERSION 3.0.2)
project(husky_nav_robot)
find_package(catkin REQUIRED)
# <workspace>/pydeps (pip --target of deploy/requirements-robot.txt) on PYTHONPATH when the overlay is sourced
catkin_add_env_hooks(50.husky_nav_pydeps SHELLS sh DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/env-hooks)
catkin_package()
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
