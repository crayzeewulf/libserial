dnl Indicate the package name and the version to automake
AC_INIT([libserial], [1.1.0])

dnl Indicate the configuration revision number
AC_REVISION($Revision: 1.15 $)

dnl Input and Output configuration information

AC_CONFIG_SRCDIR([src/SerialStream.cpp])
AM_CONFIG_HEADER(config.h)
AC_CONFIG_MACRO_DIR([m4])
dnl "foreign": LibSerial is not a GNU package. Without it, automake requires a
dnl COPYING file and, since LibSerial's license is in LICENSE.txt, installs
dnl the GNU GPL as COPYING, which "make dist" would then ship as the license.
AM_INIT_AUTOMAKE([foreign])
AM_MAINTAINER_MODE

dnl Checks for programs.
AC_PROG_AWK
AC_PROG_CC
AC_PROG_CXX
AC_PROG_INSTALL
AC_PROG_LIBTOOL
AC_PROG_LN_S
AC_PROG_MAKE_SET

dnl LibSerial requires at least C++17, as in CMakeLists.txt (GoogleTest 1.17
dnl and later also require it).
AX_CXX_COMPILE_STDCXX(17, noext, mandatory)

AC_CHECK_PROG(DOCBOOK2PDF, docbook2pdf, docbook2pdf, no)

if test "x$DOCBOOK2PDF" == "xno"; then
	AC_MSG_WARN([Could not find docbook2pdf. Disabling creation of user manual.])
	HAVE_DOCBOOK2PDF="no"
else
	HAVE_DOCBOOK2PDF="yes"
fi

AC_SUBST(DOCBOOK2PDF)
AM_CONDITIONAL(HAVE_DOCBOOK2PDF, test x$HAVE_DOCBOOK2PDF = xyes)

dnl Checks for header files.
AC_CHECK_HEADERS(fcntl.h unistd.h)

dnl Checks for typedefs, structures, and compiler characteristics.
AC_C_CONST
AC_C_INLINE

AC_ARG_WITH([python3],
	AS_HELP_STRING([--without-python3], [Disable Python bindings]),
	[], [with_python3=yes])
AM_CONDITIONAL([PYTHON], [test "${with_python3}" != "no"])

AC_ARG_ENABLE([tests],
	AS_HELP_STRING([--disable-tests], [Disable tests]),
	[], [enable_tests=yes])
AM_CONDITIONAL([TESTS], [test "${enable_tests}" != "no"])

dnl Values substituted into doxygen.conf.in, which is shared with CMake
AC_SUBST([PROJECT_VERSION], [$PACKAGE_VERSION])
AC_SUBST([LIBSERIAL_DOXYGEN_OUTPUT_DIRECTORY], [docs/doxygen])

dnl test/AvailablePortsUnitTests.cpp intercepts open() and ioctl() with the
dnl GNU linker's --wrap option, which test/Makefile.am only enables on Linux.
AS_CASE([$host_os], [linux*], [is_linux=yes], [is_linux=no])
AM_CONDITIONAL([LINUX], [test "${is_linux}" = "yes"])

AC_OUTPUT([Makefile
doxygen.conf
libserial.spec
docs/UML/Makefile
docs/Makefile
examples/Makefile
sip/configure.py
sip/Makefile
src/Makefile
src/libserial/Makefile
test/Makefile
libserial.pc])
