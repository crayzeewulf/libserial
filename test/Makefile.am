AM_CXXFLAGS = -Weffc++

AM_CPPFLAGS = -I@top_srcdir@/src

noinst_PROGRAMS = unit_tests UnitTests

unit_tests_SOURCES = unit_tests.cpp

unit_tests_LDADD = \
	../src/libserial.la \
	-lboost_unit_test_framework

noinst_HEADERS = \
	SerialPortUnitTests.h \
	SerialStreamUnitTests.h \
	MultiThreadUnitTests.h \
	UnitTests.h

UnitTests_SOURCES = \
	SerialPortUnitTests.cpp \
	SerialStreamUnitTests.cpp \
	MultiThreadUnitTests.cpp \
	OpenFileDescriptorUnitTests.cpp \
	UnitTests.cpp \
	AvailablePortsUnitTests.cpp

if LINUX
# AvailablePortsUnitTests.cpp intercepts the open() and ioctl() calls made by
# LibSerial to present fake serial devices. --wrap only redirects calls from
# objects linked into the program itself, so link the static libserial
# (libtool -static) rather than the shared library.
UnitTests_LDFLAGS = -static -Wl,--wrap=open,--wrap=ioctl
endif

UnitTests_LDADD = \
	../src/libserial.la \
	-lgtest \
    -lgtest_main \
	-lpthread
