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

# 2.0.0 removes interfaces that 1.x exported, so the soname moves to
# libserial.so.2. libtool's -version-info current:revision:age cannot
# express that: removing interfaces needs a new "current" (3, since 1.1.x
# used 2) with age 0, which would name the library libserial.so.3. Instead,
# -version-number sets the file name and soname from the release version,
# as CMake does with VERSION and SOVERSION in src/CMakeLists.txt, giving
# libserial.so.2.0.0 with soname libserial.so.2.
libserial_la_LDFLAGS = -version-number 2:0:0
