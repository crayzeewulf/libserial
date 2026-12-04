# Libserial

Thanks for checking out LibSerial!  LibSerial provides a convenient, object oriented approach to accessing serial ports on Linux operating system.

After you get to know LibSerial a bit, if you find that you have ideas for improvement, please be sure to let us know!

If you simply want to use LibSerial and you already utilize a Debian Linux distribution, use apt to install the current release package:

```sh
sudo apt install libserial-dev
```

   > 
   > Note that the above command may install an older version of LibSerial (e.g. 0.6.0 on Ubuntu 18.04). 
   > In order to use the latest features and the example project mentioned below, please build the 
   > library from source code as described in 
   > [here](https://github.com/crayzeewulf/libserial#developers). We are working to 
   > release updated versions of the library from package repositories of major Linux distribution
   > in the mean time and apologize for the inconvenience.
   > 

Example code to demonstrate how to use the library can be found in the [`examples`](https://github.com/crayzeewulf/libserial/tree/master/examples) directory.
A self-contained example project that uses CMake and pkg-config to build against an installed LibSerial can be found in [`examples/example_project`](https://github.com/crayzeewulf/libserial/tree/master/examples/example_project) directory.

## Developers

If you are a developer and would like to make use of the latest code, you will
need to have a few packages installed to build LibSerial: a C++ compiler with
C++20 support (GCC 11 or Clang 10 or later), autotools, cmake, doxygen, sphinx,
pkg-config, and Google Test (gtest). The optional Python bindings also need the
Python 3 development files and SIP 6.8.1 or later. The following commands
should install the required packages for Debian/Ubuntu users:

```sh
sudo apt update
sudo apt install g++ git autogen autoconf build-essential cmake graphviz \
                 libgtest-dev libtool \
                 python3-dev python3-sipbuild doxygen python3-sphinx pkg-config \
                 python3-sphinx-rtd-theme
```


If you get the source code from github and would like to install the library, there are a few steps you will need to accomplish:

### Building Using CMake

If you are using CMake, to build the library you can simply run the `compile.sh` script:

```sh
./compile.sh
```

To install the library:

```sh
cd build
sudo make install
```

You can specify an installation directory different from the default, (/usr/local/), by replacing the `cmake ..` command in the `compile.sh` script.  For example, to install under `/usr` instead of the `/usr/local` directory, use the following:

```sh
cmake -DCMAKE_INSTALL_PREFIX=/usr ..
```

### Python Bindings

The `sip` directory holds Python bindings generated with SIP 6. Both build
systems build them when Python 3's development files (`Python.h`) and SIP
6.8.1 or later are installed for Python 3 (the `python3-dev` and
`python3-sipbuild` packages on Debian 13 and Ubuntu 24.04 or later, or
`pip install 'sip>=6.8.1,<7'`) and skip them otherwise. CMake also needs to
be version 3.18 or later. Pass `-DLIBSERIAL_PYTHON_ENABLE=ON` to CMake, or
`--with-python3` to `configure`, to make a missing requirement an error, or
`OFF` / `--without-python3` to skip them.

The module is imported as `libserial`:

```python
import libserial

port = libserial.SerialPort("/dev/ttyUSB0", libserial.BaudRate.BAUD_9600)
port.Write(b"hello\n")
print(port.ReadLine(msTimeout=1000))
```

It is installed, with a `libserial.pyi` type stub, into the `site-packages`
(on Debian and Ubuntu, `dist-packages`) directory under the installation
prefix that Python searches. If Python searches no such directory under the
prefix, it goes into `lib/pythonX.Y/site-packages` (`lib64` on some systems)
there, which then has to be added to `PYTHONPATH`. To install it elsewhere, pass
`-DLIBSERIAL_PYTHON_INSTALL_DIR=DIR` to CMake (relative to the prefix) or run
`make install pyexecdir=DIR`.

The CMake build links LibSerial into the module statically. The Autotools
build links the module to the shared `libserial.so`, so the two must be
installed together; outside the system library directories the module finds
it through a runtime search path.

`sip/test_libserial.py` tests the bindings against a pseudoterminal and runs
with `ctest -R PythonBindings` (CMake) or `make check` (Autotools).
`sip/send_test.py`, `sip/recv_test.py` and `sip/test_control_lines.py` are
examples for real ports.

### Building Using GNU Autotools

GNU Autotools builds the unit tests by default and links them against the system's Google Test libraries, which the `libgtest-dev` package above provides. To skip the tests, pass `--disable-tests` to `configure`.

To generate the configure script:

```sh
make -f Makefile.dist
```

To execute the `configure` script, first create a build directory, then run the script from the build directory as follows:

```sh
../configure
```

You can specify an installation directory different from the default, (`/usr/local/`), by adding `--prefix=/installation/directory/path/` to the configure command.  For example, to install into the top level include directory as the package manager would accomplish, you can simply run the following:

```sh
./configure --prefix=/usr/
```

Once you have executed the `configure` script, you can build the library with `make` and install with `make install`:

```sh
make
sudo make install
```

## Example Code and Unit Tests

If you are interested in running the unit tests or example code, ensure serial port names are appropriate for your hardware configuration in the `examples/` directory files and in the `test/UnitTests.h` file as such:

```cpp
constexpr const char* const SERIAL_PORT_1 = "/dev/ttyUSB0" ;
constexpr const char* const SERIAL_PORT_2 = "/dev/ttyUSB1" ;
```

Example code and Unit test executables are easily built using the cmake compile script and can be run from the `build` directory:

```sh
./compile
```

```sh
./build/bin/UnitTests
```

```sh
./build/bin/SerialPortReadWriteExample
```

Unit test executables built using make can be run from the `build` directory in the following manner:

```sh
ctest -V .
```

## Hardware and Software Considerations

If needed, you can grant user permissions to utilize the hardware ports in the following manner, (afterwards a reboot is required):

```sh
sudo usermod -a -G dialout $USER
sudo usermod -a -G plugdev $USER
```

## Socat

Socat is a useful tool to allow hardware ports to communicate on the same system via a software pipe.  As an example, to allow hardware UART port `/dev/ttyS0` to communicate via software with hardware UART port `/dev/ttyS1`:

```sh
socat -d -d pty,raw,echo=0,link=/dev/ttyS0 pty,raw,echo=0,link=/dev/ttyS1
```

## Documentation

Complete documentation is available [here](https://crayzeewulf.github.io/libserial/).


> Let us know that this repository was useful to you by clicking the "star" in 
> the upper right corner of the LibSerial Github home page!
