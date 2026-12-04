#! /usr/bin/env python3
"""Print the bytes received on a serial port until Ctrl-C.

Use it with send_test.py running on the port at the other end of the cable.
"""
import argparse
import sys

import libserial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-d", "--device", default="/dev/ttyUSB1",
                        help="serial port device (default: %(default)s)")
    parser.add_argument("--hardware-flow-control", action="store_true",
                        help="use RTS/CTS flow control")
    parser.add_argument("-t", "--timeout", type=int, default=0,
                        help="give up after this many milliseconds without "
                             "data; 0 waits forever (default: %(default)s)")
    options = parser.parse_args()

    flow_control = (libserial.FlowControl.FLOW_CONTROL_HARDWARE
                    if options.hardware_flow_control
                    else libserial.FlowControl.FLOW_CONTROL_NONE)

    serial_port = libserial.SerialPort(options.device,
                                       libserial.BaudRate.BAUD_115200,
                                       libserial.CharacterSize.CHAR_SIZE_8,
                                       flow_control,
                                       libserial.Parity.PARITY_NONE,
                                       libserial.StopBits.STOP_BITS_1)
    try:
        while True:
            # A read that never times out cannot be interrupted with Ctrl-C,
            # so wait forever as a series of short reads instead.
            try:
                byte = serial_port.ReadByte(options.timeout or 100)
            except libserial.ReadTimeout:
                if options.timeout:
                    raise
                continue
            sys.stdout.write(chr(byte))
            sys.stdout.flush()
    except libserial.ReadTimeout:
        print()
        print("No data for {} ms.".format(options.timeout))
    except KeyboardInterrupt:
        print()
    finally:
        serial_port.Close()


if __name__ == "__main__":
    main()
