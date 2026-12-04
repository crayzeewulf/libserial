AM_CXXFLAGS = -Weffc++

AM_CPPFLAGS = -I@top_srcdir@/src

SUBDIRS = libserial

lib_LTLIBRARIES = libserial.la

libserial_la_SOURCES = \
	SerialPort.cpp \
	SerialStream.cpp \
	SerialStreamBuf.cpp

libserialincludedir = @includedir@/libserial
libserialinclude_HEADERS = \
	libserial/SerialPort.h \
	libserial/SerialPortConstants.h \
	libserial/SerialStream.h \
	libserial/SerialStreamBuf.h

# libtool current:revision:age. 1.1.0 adds interfaces and keeps every one
# that 1.0.0 exported, so current and age are both bumped: the library stays
# libserial.so.1, matching SOVERSION in src/CMakeLists.txt. 1.1.1 changes no
# interface, so only revision is bumped (libserial.so.1.1.1, as with CMake).
libserial_la_LDFLAGS = -version-info 2:1:1
