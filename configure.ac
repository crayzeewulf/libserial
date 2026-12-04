dnl Indicate the package name and the version to automake
AC_INIT([libserial], [1.1.1])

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

dnl LibSerial is built as C++20, as with CMAKE_CXX_STANDARD in CMakeLists.txt,
dnl which lists the minimum compilers. This check needs __cplusplus to be
dnl 202002L, so it rejects GCC 10, whose C++20 mode reports 201709L.
AX_CXX_COMPILE_STDCXX(20, noext, mandatory)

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

dnl The Python bindings need SIP 6.8.1 or later (the sipbuild module) for
dnl $PYTHON, and its Python.h. By default they are built only if both are
dnl found; --with-python3 makes a missing one an error and --without-python3
dnl skips the checks.
m4_define([LIBSERIAL_SIP_MIN_VERSION], [6.8.1])
dnl libserial_sip_at_least VERSION: true if $PYTHON imports a sipbuild whose
dnl version is VERSION (major.minor.patch, for example 6.8.1) or later.
libserial_sip_at_least ()
{
	${PYTHON} -c "import sipbuild, sys; sys.exit(sipbuild.SIP_VERSION < int(''.join('%02x' % int(part) for part in sys.argv@<:@1@:>@.split('.')), 16))" "$1" 2>/dev/null
}
AC_ARG_WITH([python3],
	AS_HELP_STRING([--with-python3],
		[Build the Python bindings, which need SIP ]LIBSERIAL_SIP_MIN_VERSION[ or later @<:@default=check@:>@]),
	[], [with_python3=check])
build_python=no
if test "x${with_python3}" != "xno"; then
	AM_PATH_PYTHON([3.8], [], [PYTHON=no])
	if test "x${PYTHON}" != "xno"; then
		AC_MSG_CHECKING([for SIP ]LIBSERIAL_SIP_MIN_VERSION[ or later for ${PYTHON}])
		if libserial_sip_at_least LIBSERIAL_SIP_MIN_VERSION && ! libserial_sip_at_least 7.0.0; then
			build_python=yes
		fi
		AC_MSG_RESULT([${build_python}])
		PYTHON_EXT_SUFFIX=`${PYTHON} -c "import sysconfig; print(sysconfig.get_config_var('EXT_SUFFIX'))"`
		PYTHON_INCLUDES=`${PYTHON} -c "import sysconfig; paths = sysconfig.get_paths(); print(' '.join('-I' + d for d in dict.fromkeys((paths@<:@'include'@:>@, paths@<:@'platinclude'@:>@))))"`
		dnl Install into the site-packages (or dist-packages) directory
		dnl under the prefix that $PYTHON searches; see
		dnl sip/python_install_dir.py. Override it with
		dnl "make install pyexecdir=DIR".
		libserial_prefix="${exec_prefix}"
		test "x${libserial_prefix}" = "xNONE" && libserial_prefix="${prefix}"
		test "x${libserial_prefix}" = "xNONE" && libserial_prefix="${ac_default_prefix}"
		libserial_pydir=`${PYTHON} "${srcdir}/sip/python_install_dir.py" "${libserial_prefix}"`
		pyexecdir="\${exec_prefix}/${libserial_pydir}"
		dnl CMake requires Python3's Development.Module; check for the
		dnl same headers here (python3-dev on Debian and Ubuntu).
		if test "x${build_python}" = "xyes"; then
			libserial_save_CPPFLAGS="${CPPFLAGS}"
			CPPFLAGS="${CPPFLAGS} ${PYTHON_INCLUDES}"
			AC_CHECK_HEADER([Python.h], [], [build_python=no])
			CPPFLAGS="${libserial_save_CPPFLAGS}"
		fi
	fi
	if test "x${build_python}" = "xno"; then
		if test "x${with_python3}" = "xyes"; then
			AC_MSG_ERROR([The Python bindings need Python 3 with its development headers (Python.h) and SIP ]LIBSERIAL_SIP_MIN_VERSION[ or later (pip install 'sip>=]LIBSERIAL_SIP_MIN_VERSION[,<7').])
		fi
		AC_MSG_WARN([Python.h or SIP ]LIBSERIAL_SIP_MIN_VERSION[ or later not found for Python 3: not building the Python bindings.])
	fi
fi
AM_CONDITIONAL([PYTHON], [test "${build_python}" = "yes"])
dnl See sip/SerialPortConstants.sip.
SIP_DISABLED_FEATURES=
if test "x${build_python}" = "xyes"; then
	AC_LANG_PUSH([C++])
	AC_MSG_CHECKING([for baud rates above 2000000])
	AC_PREPROC_IFELSE([AC_LANG_SOURCE([[
#include <termios.h>
#if !(__MAX_BAUD > B2000000)
#error Baud rates above 2000000 are not available
#endif
]])], [AC_MSG_RESULT([yes])],
	[AC_MSG_RESULT([no])
	 SIP_DISABLED_FEATURES='"BAUD_ABOVE_2000000"'])
	AC_LANG_POP([C++])
fi
AC_SUBST([SIP_DISABLED_FEATURES])
dnl See abi-version in sip/pyproject.toml.in.
SIP_ABI_VERSION_SETTING=
if test "x${build_python}" = "xyes"; then
	if ! libserial_sip_at_least 6.10.0; then
		SIP_ABI_VERSION_SETTING='abi-version = "13.1"'
	fi
fi
AC_SUBST([SIP_ABI_VERSION_SETTING])
dnl See %Platforms in sip/libserial.sip: "Linux" wherever __linux__ is
dnl defined (linux-gnu, linux-android, ...), "Other" elsewhere.
AS_CASE([$host_os], [linux*], [SIP_PLATFORM_TAG=Linux], [SIP_PLATFORM_TAG=Other])
AC_SUBST([SIP_PLATFORM_TAG])
AC_SUBST([PYTHON_EXT_SUFFIX])
AC_SUBST([PYTHON_INCLUDES])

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
sip/pyproject.toml
sip/Makefile
src/Makefile
src/libserial/Makefile
test/Makefile
libserial.pc])
