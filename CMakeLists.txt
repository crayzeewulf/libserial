#
# Minimum version is 3.12, the first CMake that knows the C++20 standard.
# Building the tests needs 3.16 (GoogleTest's own minimum), and the Python
# bindings need 3.18 (see below).
#
CMAKE_MINIMUM_REQUIRED(VERSION 3.12)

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
PROJECT(LibSerial LANGUAGES C CXX VERSION 1.1.1)

#
# Build the tests, examples, Python bindings and docs by default only when
# LibSerial is the top-level project. When it is pulled into another project
# with add_subdirectory() or FetchContent, they default to OFF so that the
# parent project does not need GoogleTest, Python or Doxygen, and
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
#
# The Python bindings (see sip/CMakeLists.txt) need CMake 3.18 or later and a
# Python 3 with its development files and SIP 6.8.1 or later (the sipbuild
# module, from "pip install sip" or a package such as python3-sipbuild). They
# are built by default only when LibSerial is the top-level project and all of
# these are found. Turning them on explicitly makes a missing requirement an
# error.
#
set(LIBSERIAL_SIP_MIN_VERSION 6.8.1)
set(LIBSERIAL_SIP_REQUIREMENT "SIP ${LIBSERIAL_SIP_MIN_VERSION} or later")

# Sets LIBSERIAL_SIP_VERSION to the version of SIP that Python3_EXECUTABLE
# imports (empty if none) and LIBSERIAL_SIP_FOUND to whether it is a SIP 6
# release no older than LIBSERIAL_SIP_MIN_VERSION.
function(libserial_find_sip)
  execute_process(
    COMMAND ${Python3_EXECUTABLE} -c "import sipbuild; print(sipbuild.SIP_VERSION_STR)"
    RESULT_VARIABLE result
    OUTPUT_VARIABLE version
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET)
  if (NOT result EQUAL 0)
    set(version "")
  endif()
  if (version AND version VERSION_GREATER_EQUAL LIBSERIAL_SIP_MIN_VERSION
      AND version VERSION_LESS 7)
    set(LIBSERIAL_SIP_FOUND TRUE PARENT_SCOPE)
  else()
    set(LIBSERIAL_SIP_FOUND FALSE PARENT_SCOPE)
  endif()
  set(LIBSERIAL_SIP_VERSION "${version}" PARENT_SCOPE)
endfunction()

set(LIBSERIAL_PYTHON_DEFAULT OFF)
if (LIBSERIAL_IS_TOP_LEVEL AND NOT DEFINED LIBSERIAL_PYTHON_ENABLE)
  if (CMAKE_VERSION VERSION_LESS 3.18)
    message(STATUS "The Python bindings need CMake 3.18 or later: not building them")
  else()
    find_package(Python3 3.8 COMPONENTS Interpreter Development.Module QUIET)
    if (Python3_FOUND)
      libserial_find_sip()
      set(LIBSERIAL_PYTHON_DEFAULT ${LIBSERIAL_SIP_FOUND})
    endif()
    if (NOT LIBSERIAL_PYTHON_DEFAULT)
      message(STATUS "Python 3 development files or ${LIBSERIAL_SIP_REQUIREMENT} "
                     "not found: not building the Python bindings")
    endif()
  endif()
endif()
option(LIBSERIAL_PYTHON_ENABLE
       "Enables building the Python bindings (needs ${LIBSERIAL_SIP_REQUIREMENT})"
       ${LIBSERIAL_PYTHON_DEFAULT})
option(LIBSERIAL_BUILD_DOCS "Build the Doxygen docs" ${LIBSERIAL_IS_TOP_LEVEL})

#
# Project specific options and variables
#
OPTION(INSTALL_STATIC "Install static library." ON)
OPTION(INSTALL_SHARED "Install shared object library." ON)

#
# LibSerial is built as C++20 and requires GCC 11 or Clang 10 or later (the
# first releases whose C++20 mode reports __cplusplus as 202002L, which the
# Autotools check in configure.ac requires). An older Clang may not parse the
# C++20 headers of a newer GCC's standard library (<chrono>, for example);
# use a Clang at least as new as the libstdc++ it builds against, or libc++.
# Programs using LibSerial are not affected: its public headers compile as
# any standard from C++11 on.
#
SET(CMAKE_CXX_STANDARD 20)
SET(CMAKE_CXX_STANDARD_REQUIRED ON)
SET(CMAKE_CXX_EXTENSIONS OFF)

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
if (LIBSERIAL_PYTHON_ENABLE)
  if (CMAKE_VERSION VERSION_LESS 3.18)
    message(FATAL_ERROR "The Python bindings need CMake 3.18 or later. "
                        "Set LIBSERIAL_PYTHON_ENABLE to OFF to build without them.")
  endif()
  find_package(Python3 3.8 COMPONENTS Interpreter Development.Module REQUIRED)
  libserial_find_sip()
  if (NOT LIBSERIAL_SIP_FOUND)
    message(FATAL_ERROR "The Python bindings need ${LIBSERIAL_SIP_REQUIREMENT} "
                        "(the sipbuild module) for ${Python3_EXECUTABLE}. Install "
                        "it, for example with \"pip install 'sip>=${LIBSERIAL_SIP_MIN_VERSION},<7'\", "
                        "or set LIBSERIAL_PYTHON_ENABLE to OFF to build without "
                        "the bindings.")
  endif()
  message(STATUS "Building the Python bindings with SIP ${LIBSERIAL_SIP_VERSION}")
endif()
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
ADD_SUBDIRECTORY(src)
#
# After src, because the bindings change a property of libserial_static.
#
if (LIBSERIAL_PYTHON_ENABLE)
  ADD_SUBDIRECTORY(sip)
endif()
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
