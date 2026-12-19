# OPC UA: open62541 (its amalgamation, MPL 2.0) with mbedTLS for the encrypted security policies.

find_package(MbedTLS 3 CONFIG QUIET)
if(NOT MbedTLS_FOUND)
  include(FetchContent)
  FetchContent_Declare(mbedtls
    GIT_REPOSITORY https://github.com/Mbed-TLS/mbedtls.git
    GIT_TAG v3.6.2
    GIT_SHALLOW TRUE
    GIT_SUBMODULES framework)
  set(ENABLE_TESTING OFF CACHE INTERNAL "")
  set(ENABLE_PROGRAMS OFF CACHE INTERNAL "")
  set(GEN_FILES OFF CACHE INTERNAL "")
  set(MBEDTLS_FATAL_WARNINGS OFF CACHE INTERNAL "")
  set(USE_SHARED_MBEDTLS_LIBRARY OFF CACHE INTERNAL "")
  set(USE_STATIC_MBEDTLS_LIBRARY ON CACHE INTERNAL "")
  set(DISABLE_PACKAGE_CONFIG_AND_INSTALL ON CACHE INTERNAL "")
  FetchContent_MakeAvailable(mbedtls)
  set(CTRL3D_MBEDTLS mbedtls mbedx509 mbedcrypto)
else()
  set(CTRL3D_MBEDTLS MbedTLS::mbedtls MbedTLS::mbedx509 MbedTLS::mbedcrypto)
endif()

add_library(ctrl3d_open62541 STATIC open62541.c)
target_include_directories(ctrl3d_open62541 SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(ctrl3d_open62541 PRIVATE ${CTRL3D_MBEDTLS})
set_target_properties(ctrl3d_open62541 PROPERTIES C_STANDARD 99 POSITION_INDEPENDENT_CODE ON)
# Not our code: its warnings are not ours to fix.
if(MSVC)
  target_compile_options(ctrl3d_open62541 PRIVATE /w)
  target_compile_definitions(ctrl3d_open62541 PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
  target_compile_options(ctrl3d_open62541 PRIVATE -w)
endif()
if(WIN32)
  target_link_libraries(ctrl3d_open62541 PUBLIC ws2_32 iphlpapi bcrypt)
elseif(APPLE)
  target_link_libraries(ctrl3d_open62541 PUBLIC m)
  # The amalgamation asks for _XOPEN_SOURCE 600, which on macOS hides the BSD socket names it uses
  # (SO_REUSEPORT, NI_MAXHOST, the multicast options): ask for them back.
  target_compile_definitions(ctrl3d_open62541 PRIVATE _DARWIN_C_SOURCE)
else()
  target_link_libraries(ctrl3d_open62541 PUBLIC m rt)
endif()
