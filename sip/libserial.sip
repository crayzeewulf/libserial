// Python bindings for LibSerial, generated with SIP 6 (sip-build).
//
// The module is built by CMake (sip/CMakeLists.txt) or Autotools
// (sip/Makefile.am). Both configure sip/pyproject.toml.in, run sip-build,
// and install the resulting extension module as "libserial".

%Module(name=libserial, language="C++", use_argument_names=True, keyword_arguments="All")

// "Linux" enables what LibSerial's headers only declare under __linux__
// (the baud rates above 230400 and GetAvailableSerialPorts()); every other
// system, macOS included, gets "Other".
%Platforms {Linux Other}

// LibSerial's types live in the LibSerial namespace, but the Python module is
// flat (libserial.SerialPort, libserial.BaudRate, ...), so the specification
// files declare them at global scope and these declarations resolve them.
%ModuleHeaderCode
#include <libserial/SerialPort.h>
#include <libserial/SerialPortConstants.h>

using LibSerial::BaudRate;
using LibSerial::CharacterSize;
using LibSerial::DataBuffer;
using LibSerial::FlowControl;
using LibSerial::Parity;
using LibSerial::SerialPort;
using LibSerial::StopBits;
%End

%Include types.sip
%Include exceptions.sip
%Include SerialPortConstants.sip
%Include SerialPort.sip
