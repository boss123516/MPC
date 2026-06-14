cmake_minimum_required(VERSION 3.5)
project(mpc)

# Default to C++17 (required for structured bindings)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
foreach(PACKAGE 
  ament_cmake 
  ament_cmake_python
  rclcpp
  rclpy 
  geometry_msgs
  nav_msgs
  ackermann_msgs
  sensor_msgs
  std_msgs
  visualization_msgs
  Eigen3
  tf2
  tf2_ros
  ament_index_cpp  
  # [수정] 여기서 에러를 유발하던 osqp_eigen_vendor를 삭제했습니다.
)
  find_package(${PACKAGE} REQUIRED)
endforeach()

# 직접 소스코드로 설치한 OsqpEigen만 깔끔하게 불러옵니다.
find_package(OsqpEigen REQUIRED)

# ── [추가] CPU 멀티코어 가속을 위한 OpenMP 패키지 탐색 ────────────────
find_package(OpenMP REQUIRED)

# Include Cpp "include" directory
include_directories(include)
include_directories(
  ${EIGEN3_INCLUDE_DIRS}
)

# Create Cpp executable
add_executable(mpc_node src/mpc_node.cpp)

target_include_directories(mpc_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)

# [수정] 여기서도 에러를 유발하던 osqp_eigen_vendor를 삭제했습니다.
ament_target_dependencies(mpc_node
  rclcpp geometry_msgs ackermann_msgs nav_msgs sensor_msgs std_msgs visualization_msgs tf2 tf2_ros ament_index_cpp
)

# ── [수정] OsqpEigen과 병렬 연산용 OpenMP 라이브러리를 함께 링크 ──────
target_link_libraries(mpc_node 
  OsqpEigen::OsqpEigen
  OpenMP::OpenMP_CXX
)

# Install Cpp executables
install(TARGETS
  mpc_node
  DESTINATION lib/${PROJECT_NAME})

# CSV 데이터 폴더 설치
install(DIRECTORY data
  DESTINATION share/${PROJECT_NAME})

# Header files 설치
install(DIRECTORY include/
  DESTINATION include)

# Install Python modules
ament_python_install_package(${PROJECT_NAME})

# Install Python executables
install(PROGRAMS
  scripts/mpc_node.py
  scripts/utils.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()