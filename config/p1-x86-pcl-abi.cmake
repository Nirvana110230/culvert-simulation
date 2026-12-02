# Jammy's x86-64 PCL binaries use the baseline Eigen allocation and alignment ABI.
# This compile option follows the flags appended by the pinned P1 CMakeLists.
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
  add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:-march=x86-64>"
                      "$<$<COMPILE_LANGUAGE:CXX>:-mtune=generic>")
endif()
