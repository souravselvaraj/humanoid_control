# Unitree SDK2 (HC_WITH_SDK2 only): the installation in /usr/local, pinned by content. The vendor ships binaries without a
# version, so the files themselves are compared with those of github.com/unitreerobotics/unitree_sdk2 at commit 21d0a3b
# (bundled CycloneDDS 0.10.2). Another CycloneDDS on the machine must not be picked up (ABI).
set(_sdk2_x86_64
    "lib/libunitree_sdk2.a" 08402aea74150dfbfc3fbfded4ca746916a8d892b54d2bade0cbf392a3be4029
    "lib/libddsc.so" 4038630c231412f7b34a2ea60df192bbdebd0a57f22ac7f35c1b6d28323e695c
    "lib/libddscxx.so" d3e7c1b03123c2745839f2465041777ded090ad66d62f1372949209254f7ebe5
    "include/unitree/idl/hg/LowCmd_.hpp" 3e2760c3475c7a7a003785c22f1c841c186a283cc2c415019eea2a908ecae4f7
    "include/unitree/idl/hg/LowState_.hpp" e01be29667100a6f2cd829b3ea8a90f846271b20a0cde96331ceecfb4d46e042)
if(NOT CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
  message(FATAL_ERROR "HC_WITH_SDK2: only the x86_64 SDK is pinned (laptop-based deployment); got ${CMAKE_SYSTEM_PROCESSOR}")
endif()
set(HC_SDK2_PREFIX "/usr/local" CACHE PATH "Installation prefix of unitree_sdk2")
list(LENGTH _sdk2_x86_64 _n)
math(EXPR _last "${_n} - 1")
foreach(_i RANGE 0 ${_last} 2)
  math(EXPR _j "${_i} + 1")
  list(GET _sdk2_x86_64 ${_i} _file)
  list(GET _sdk2_x86_64 ${_j} _want)
  if(NOT EXISTS "${HC_SDK2_PREFIX}/${_file}")
    message(FATAL_ERROR "unitree_sdk2: ${HC_SDK2_PREFIX}/${_file} not found")
  endif()
  file(SHA256 "${HC_SDK2_PREFIX}/${_file}" _got)
  if(NOT _got STREQUAL _want)
    message(FATAL_ERROR "unitree_sdk2: ${HC_SDK2_PREFIX}/${_file} is not the pinned file (commit 21d0a3b)\n  expected ${_want}\n  found    ${_got}")
  endif()
endforeach()
find_package(unitree_sdk2 REQUIRED CONFIG PATHS "${HC_SDK2_PREFIX}/lib/cmake/unitree_sdk2" NO_DEFAULT_PATH)
message(STATUS "unitree_sdk2: pinned files of commit 21d0a3b in ${HC_SDK2_PREFIX}")
