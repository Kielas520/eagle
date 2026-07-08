cmake_minimum_required(VERSION 3.8)
project(tron_description)

find_package(ament_cmake REQUIRED)

find_package(Python3 COMPONENTS Interpreter REQUIRED)

# meshes 软链到官方 robot-description（不纳入 git）
set(LIMX_MESHES "${CMAKE_CURRENT_SOURCE_DIR}/meshes")
if(NOT EXISTS "${LIMX_MESHES}")
  message(FATAL_ERROR
    "tron_description/meshes 不存在。请执行:\n"
    "  ln -sfn ~/models/limx/robot-description/tron2/DACH_TRON2A/meshes "
    "${CMAKE_CURRENT_SOURCE_DIR}/meshes")
endif()

# 确保 URDF mesh 指向 tron_description（防止从官方 robot.urdf 覆盖后路径错误）
execute_process(
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/patch_urdf_mesh_paths.py
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
)

install(DIRECTORY urdf config meshes
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
