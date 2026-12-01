#
# Minimum version is 3.10 (this supports Ubuntu 18.04 and later, for example)
#
CMAKE_MINIMUM_REQUIRED(VERSION 3.10)

#
# Give files extracted by ExternalProject (the GoogleTest download) the time
# of extraction as their timestamp. This is CMake's recommended behavior and
# silences the CMP0135 warning on CMake 3.24 and later (see issue #192).
#
if (POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()

#
# Project version numbering using semantic versioning. See:
# https://semver.org/
#
# These are used to set VERSION and SOVERSION properties of the LibSerial
# libarary. See:
# - https://cmake.org/cmake/help/latest/prop_tgt/SOVERSION.html
# - https://cmake.org/cmake/help/latest/prop_tgt/VERSION.html
#
PROJECT(LibSerial LANGUAGES C CXX VERSION 1.0.0)

#
# Build the tests, examples, Python bindings and docs by default only when
# LibSerial is the top-level project. When it is pulled into another project
# with add_subdirectory() or FetchContent, they default to OFF so that the
# parent project does not need GoogleTest, Boost, Python or Doxygen, and
# cross-compiled parents are not tripped up by them (see issue #189). Any of
# them can still be turned on explicitly.
#
if (CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
  set(LIBSERIAL_IS_TOP_LEVEL ON)
else()
  set(LIBSERIAL_IS_TOP_LEVEL OFF)
endif()

option(LIBSERIAL_ENABLE_TESTING "Enables building unit tests" ${LIBSERIAL_IS_TOP_LEVEL})
option(LIBSERIAL_BUILD_EXAMPLES "Enables building example programs" ${LIBSERIAL_IS_TOP_LEVEL})
option(LIBSERIAL_PYTHON_ENABLE "Enables building the library with Python SIP bindings" ${LIBSERIAL_IS_TOP_LEVEL})
option(LIBSERIAL_BUILD_DOCS "Build the Doxygen docs" ${LIBSERIAL_IS_TOP_LEVEL})

#
# Project specific options and variables
#
OPTION(INSTALL_STATIC "Install static library." ON)
OPTION(INSTALL_SHARED "Install shared object library." ON)

#
# LibSerial requies a C++ compiler that supports at least C++17 standard
#
SET(CMAKE_CXX_STANDARD 17)
SET(CMAKE_STANDARD_REQUIRES ON)

INCLUDE(ExternalProject)

if (LIBSERIAL_ENABLE_TESTING)
  ENABLE_TESTING()
endif()
SET(CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)

#
# Create compile_commands.json file so that it may be used by various
# editors/plugins/IDEs that support it.
#
SET(CMAKE_EXPORT_COMPILE_COMMANDS 1)

#
# Use GNU standard installation directories. CMake will use /usr/local
# as the default install directory. Users may override this by setting
# CMAKE_INSTALL_PREFIX. For example:
#
# cd build && cmake -DCMAKE_INSTALL_PREFIX=/usr ..
#
INCLUDE(GNUInstallDirs)

#
# Prefer -pthread compiler and linker flag when using libpthread. This must
# be set before call to FIND_PACKAGE(Threads).
#
SET(THREADS_HAVE_PTHREAD_ARG 1)
if (LIBSERIAL_BUILD_DOCS)
  FIND_PACKAGE(Doxygen REQUIRED)
endif()
if (LIBSERIAL_ENABLE_TESTING)
  FIND_PACKAGE(Boost COMPONENTS unit_test_framework REQUIRED)
endif()
if (LIBSERIAL_PYTHON_ENABLE)
  FIND_PACKAGE(PythonLibs REQUIRED)
endif()
#FIND_PACKAGE(SIP REQUIRED)
FIND_PACKAGE(Threads REQUIRED)

#
# Use -DCMAKE_BUILD_TYPE=Release or -DCMAKE_BUILD_TYPE=Debug to let CMake
# decide whether to use debug or optimization flags. We should not hard-code
# them here. Similarly, let CMake handle flags needed for shared object files
# (such as -fPIC). Additionally, "-pthread" flag will also be handled by CMake
# via the use of CMAKE_THREAD_LIBS_INIT (cmake < 3.1) or Threads::Threads.
#
ADD_DEFINITIONS(
  -Wall
  -Wcast-align
  -Wchar-subscripts
  -Wdouble-promotion
  -Wextra
  -Wfatal-errors
  -Wformat
  -Wformat-security
  -Wlogical-op
  -Wno-format-extra-args
  -Wno-long-long
  -Wno-parentheses
  -Wno-psabi
  -Wno-variadic-macros
  -Woverlength-strings
  -Wpacked
  -Wpointer-arith
  -Wunused-local-typedefs
  -Wwrite-strings

  -fstrict-aliasing
  -fno-check-new
  -fno-common
  -fvisibility=default
  -pedantic
  )

if (LIBSERIAL_ENABLE_TESTING)
  FIND_PATH(GTEST_SRCPATH src/gtest.cc
    /usr/src/googletest/googletest
    /usr/src/googletest
    /usr/src/gtest
  )

  FIND_PACKAGE(GTest)
  SET(GTEST_DEPENDENCIES)
  SET(GTestMain gtest gtest_main)
  SET(GTEST_PREFIX "${CMAKE_CURRENT_BINARY_DIR}/gtest")
  if(NOT GTEST_FOUND)
    SET(LIBPREFIX "${CMAKE_STATIC_LIBRARY_PREFIX}")
    SET(LIBSUFFIX "${CMAKE_STATIC_LIBRARY_SUFFIX}")

    SET(GTEST_LOCATION "${GTEST_PREFIX}/src/GTestExternal-build/lib")
    SET(GTEST_LIBRARY  "${GTEST_LOCATION}/${LIBPREFIX}gtest${LIBSUFFIX}")
    SET(GTEST_MAINLIB  "${GTEST_LOCATION}/${LIBPREFIX}gtest_main${LIBSUFFIX}")

    #
    # Build GoogleTest with the same toolchain and compilers as LibSerial so
    # that cross-compiled builds link (see issue #189). BUILD_BYPRODUCTS lets
    # Ninja know which rule produces the GoogleTest libraries.
    #
    EXTERNALPROJECT_ADD(GTestExternal
      PREFIX             "${GTEST_PREFIX}"
      URL https://github.com/google/googletest/archive/refs/tags/v1.18.0.tar.gz
      URL_HASH SHA256=6e3191c1455468b3fc35a417fb565c1c5071aee1b7e7f85e30cf48a98d37d8b5
      CMAKE_ARGS
        -DCMAKE_TOOLCHAIN_FILE=${CMAKE_TOOLCHAIN_FILE}
        -DCMAKE_C_COMPILER=${CMAKE_C_COMPILER}
        -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}
        -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}
      BUILD_BYPRODUCTS   "${GTEST_LIBRARY}" "${GTEST_MAINLIB}"
      INSTALL_COMMAND ""
      )

    ADD_LIBRARY(GTest IMPORTED STATIC GLOBAL)
    SET_TARGET_PROPERTIES(GTest
      PROPERTIES
      IMPORTED_LOCATION "${GTEST_LIBRARY}"
      IMPORTED_LINK_INTERFACE_LIBRARIES "${CMAKE_THREAD_LIBS_INIT}"
      )

    ADD_LIBRARY(GTestMain IMPORTED STATIC GLOBAL)
    SET_TARGET_PROPERTIES(GTestMain
      PROPERTIES
      IMPORTED_LOCATION "${GTEST_MAINLIB}"
      IMPORTED_LINK_INTERFACE_LIBRARIES "${GTEST_LIBRARY};${CMAKE_THREAD_LIBS_INIT}"
      )
    SET(GTestMain GTestMain)
    ADD_DEPENDENCIES(GTest GTestExternal)
    ADD_DEPENDENCIES(GTestMain GTestExternal)

    EXTERNALPROJECT_GET_PROPERTY(GTestExternal source_dir)

    INCLUDE_DIRECTORIES(
      BEFORE ${GTEST_PREFIX}/src/GTestExternal/googletest/include
      ${Boost_INCLUDE_DIRS}
      )
  endif()
endif()

SET(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
SET(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
SET(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
SET(CMAKE_INSTALL_MESSAGE ALWAYS)

if (LIBSERIAL_BUILD_EXAMPLES)
  ADD_SUBDIRECTORY(examples)
endif()
if (LIBSERIAL_PYTHON_ENABLE)
  ADD_SUBDIRECTORY(sip)
endif()
ADD_SUBDIRECTORY(src)
if (LIBSERIAL_ENABLE_TESTING)
  ADD_SUBDIRECTORY(test)
endif()

#
# Create pkg-config file for cmake builds as well as autotool builds
#
set(prefix ${CMAKE_INSTALL_PREFIX})
set(exec_prefix ${prefix})
set(libdir ${CMAKE_INSTALL_FULL_LIBDIR})
set(includedir ${CMAKE_INSTALL_FULL_INCLUDEDIR})
set(VERSION ${PROJECT_VERSION})
configure_file(libserial.pc.in libserial.pc @ONLY)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/libserial.pc DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig)

if (LIBSERIAL_BUILD_DOCS)
  # Generate the Doxygen HTML into the build tree instead of the source
  # tree, and install it to CMAKE_INSTALL_DOCDIR.
  set(LIBSERIAL_DOXYGEN_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/docs/doxygen)
  file(MAKE_DIRECTORY "${LIBSERIAL_DOXYGEN_OUTPUT_DIRECTORY}")
  CONFIGURE_FILE(
    ${CMAKE_CURRENT_SOURCE_DIR}/doxygen.conf.in
    ${CMAKE_CURRENT_BINARY_DIR}/doxygen.conf @ONLY
    )

  ADD_CUSTOM_TARGET(docs ALL
    ${DOXYGEN_EXECUTABLE} ${CMAKE_CURRENT_BINARY_DIR}/doxygen.conf
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    COMMENT "Generating API documentation with Doxygen" VERBATIM
    )

  install(DIRECTORY ${LIBSERIAL_DOXYGEN_OUTPUT_DIRECTORY}/html/
    DESTINATION ${CMAKE_INSTALL_DOCDIR})
endif()

#
# Packaging support
#
if (CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    add_subdirectory(packaging)
endif()
