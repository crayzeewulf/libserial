# Python bindings, generated with SIP 6. configure only enters this directory
# when $(PYTHON) can import sipbuild (see configure.ac).
#
# sip-install generates the C++ sources from the .sip files, compiles them
# with setuptools and links them to the libtool-built libserial.so. The module
# is staged in staging/ and copied into $(pyexecdir) by "make install".

SIPFILES = \
	$(srcdir)/SerialPort.sip \
	$(srcdir)/SerialPortConstants.sip \
	$(srcdir)/exceptions.sip \
	$(srcdir)/libserial.sip \
	$(srcdir)/types.sip

EXTRA_DIST = \
	pyproject.toml.in \
	recv_test.py \
	send_test.py \
	test_control_lines.py \
	python_install_dir.py \
	test_libserial.py \
	$(SIPFILES)

all-local: staging.stamp

# setuptools compiles the C++ sources with $CXX, which configure set up with
# the C++ standard LibSerial needs (for example "g++ -std=c++17"), and the C
# sources of the sip module with Python's own C compiler and flags.
staging.stamp: pyproject.toml $(SIPFILES) $(top_builddir)/src/libserial.la
	rm -rf sip-build staging
	CXX="$(CXX)" $(PYTHON) -m sipbuild.tools.install --no-distinfo \
		--build-dir sip-build --target-dir $(abs_builddir)/staging
	touch $@

install-exec-local: staging.stamp
	$(MKDIR_P) $(DESTDIR)$(pyexecdir)
	$(INSTALL_PROGRAM) staging/libserial$(PYTHON_EXT_SUFFIX) $(DESTDIR)$(pyexecdir)

uninstall-local:
	rm -f $(DESTDIR)$(pyexecdir)/libserial$(PYTHON_EXT_SUFFIX)

# Exercises the module against a pseudoterminal; no serial hardware needed.
check-local: staging.stamp
	PYTHONPATH=staging LD_LIBRARY_PATH=$(abs_top_builddir)/src/.libs \
		DYLD_LIBRARY_PATH=$(abs_top_builddir)/src/.libs \
		$(PYTHON) $(srcdir)/test_libserial.py

clean-local:
	rm -rf sip-build staging staging.stamp
