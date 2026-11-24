# CMakeLists.txt — RK3568/3588 边缘巡检盒子 框架源码
# 目标: C++17, 仅标准库 + 线程库即可编译(硬件后端为软件仿真, 生产替换见 README)。
#
# 交叉编译瑞芯微(示例):
#   cmake -B build-arm -DCMAKE_TOOLCHAIN_FILE=toolchain-aarch64.cmake \
#         -DCMAKE_CXX_FLAGS="-mcpu=cortex-a76 -O2" && cmake --build build-arm
cmake_minimum_required(VERSION 3.16)
project(iotbox_arch LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

if(MSVC)
    add_compile_options(/W4 /wd4100 /utf-8)
else()
    add_compile_options(-Wall -Wextra -Wno-unused-parameter)
endif()

# 线程库(POSIX 下为 pthread)
find_package(Threads REQUIRED)

# 框架静态库: 除 main 外的全部实现
add_library(iotbox STATIC
    src/json.cpp
    src/runtime.cpp
    src/driver.cpp
    src/presentation.cpp
    src/business.cpp
    src/preset_align.cpp
    src/data.cpp
    src/iotbox.cpp
)
target_include_directories(iotbox PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(iotbox PUBLIC Threads::Threads)

# 端到端演示可执行文件
add_executable(iotbox_demo src/main.cpp)
target_link_libraries(iotbox_demo PRIVATE iotbox)
