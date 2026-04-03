cmake_minimum_required(VERSION 3.10)
project(cbf_safety_demo VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找Eigen库
find_package(Eigen3 REQUIRED)

# 包含目录
include_directories(
    ${CMAKE_SOURCE_DIR}/include
    ${EIGEN3_INCLUDE_DIR}
)

# 源文件
set(SOURCES
    src/main.cpp
    src/vehicle_model.cpp
    src/barrier_function.cpp
    src/qp_solver.cpp
    src/cbf_filter.cpp
    src/safety_manager.cpp
)

# 可执行文件
add_executable(cbf_demo ${SOURCES})

# 链接库
target_link_libraries(cbf_demo 
    Eigen3::Eigen
)

# 编译选项
target_compile_options(cbf_demo PRIVATE 
    -O2 
    -Wall 
    -Wextra
)

# 安装
install(TARGETS cbf_demo DESTINATION bin)
