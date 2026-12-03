\mainpage
Welcome to LibSerial
===

LibSerial provides a collection of C++ classes that allow object oriented
access to serial ports on POSIX systems.

The SerialPort class provides simplified access to serial port
settings along with a set of convenient read/write methods.<br>
This class is useful for embedded systems where a complete C++ STL
may not be available.

The SerialStream class allows access to serial ports in the same manner as
standard C++ iostream objects.

Member functions are provided in both classes for setting serial port
parameters such as baud rate, character size, flow control, etc.

LibSerial exists to simplify serial port programming on POSIX systems.<br>
Here is a short example using LibSerial:

\include main_page_example.cpp

The source tree also contains experimental Python bindings, generated with
SIP, in the sip directory. LibSerial has received the most extensive testing
on Linux.
