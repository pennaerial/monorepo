# cmake file passed into colcon inside of the cross-tools container

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)
set(CMAKE_C_COMPILER aarch64-linux-gnu-gcc)
set(CMAKE_CXX_COMPILER aarch64-linux-gnu-g++)
set(CMAKE_SYSROOT /sysroot)

# Run native build tools and find ARM64 headers, libraries and packages.
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

set(ros "${CMAKE_SYSROOT}/opt/ros/$ENV{ROS_DISTRO}")
set(lib "${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu")
list(PREPEND CMAKE_PREFIX_PATH "${ros}")

# Preserve workspace dependency paths set by colcon.
# CMake may load this toolchain multiple times, so only append ROS once.
string(FIND ":$ENV{AMENT_PREFIX_PATH}:" ":${ros}:" ros_prefix_index)
if("$ENV{AMENT_PREFIX_PATH}" STREQUAL "")
    set(ENV{AMENT_PREFIX_PATH} "${ros}")
elseif(ros_prefix_index EQUAL -1)
    set(ENV{AMENT_PREFIX_PATH} "$ENV{AMENT_PREFIX_PATH}:${ros}")
endif()

set(ENV{PKG_CONFIG_SYSROOT_DIR} "${CMAKE_SYSROOT}")
set(ENV{PKG_CONFIG_LIBDIR} "${lib}/pkgconfig:${CMAKE_SYSROOT}/usr/share/pkgconfig")

# Run ROS generators with native Python and build extensions for ARM64.
set(Python3_EXECUTABLE /usr/bin/python3)
set(Python3_INCLUDE_DIR "${CMAKE_SYSROOT}/usr/include/python3.12")
set(Python3_LIBRARY "${lib}/libpython3.12.so")
set(Python3_NumPy_INCLUDE_DIR "${CMAKE_SYSROOT}/usr/lib/python3/dist-packages/numpy/core/include")

# Resolve indirect dependencies without embedding build paths in the executable.
set(search "${ros}/lib:${ros}/lib/aarch64-linux-gnu:${lib}:${lib}/blas:${lib}/lapack:${lib}/pulseaudio")
set(CMAKE_EXE_LINKER_FLAGS_INIT "-Wl,-rpath-link,${search}")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "-Wl,-rpath-link,${search}")
