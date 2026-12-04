ADD_EXECUTABLE(UnitTests
  SerialPortUnitTests.cpp
  AvailablePortsUnitTests.cpp
  SerialStreamUnitTests.cpp
  ConstCorrectnessUnitTests.cpp
  MultiThreadUnitTests.cpp
  OpenFileDescriptorUnitTests.cpp
  UnitTests.cpp
  )

TARGET_LINK_LIBRARIES(UnitTests
  libserial_static
  ${GTestMain}
)

#
# AvailablePortsUnitTests.cpp intercepts open() and ioctl() to present fake
# serial devices to GetAvailableSerialPorts(). The interceptors pass every
# other call through to the real functions.
#
if (CMAKE_SYSTEM_NAME STREQUAL "Linux")
  TARGET_LINK_LIBRARIES(UnitTests "-Wl,--wrap=open,--wrap=ioctl")
endif()

target_include_directories(UnitTests PRIVATE ${PROJECT_SOURCE_DIR}/src)

ADD_TEST(NAME UnitTests COMMAND UnitTests)
