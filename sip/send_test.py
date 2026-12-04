#! /usr/bin/env python3
"""Write the letters A to Z to a serial port, over and over, until Ctrl-C.

Run recv_test.py on the port at the other end of the cable to see them.
"""
import argparse
import sys

import libserial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-d", "--device", default="/dev/ttyUSB0",
                        help="serial port device (default: %(default)s)")
    parser.add_argument("--hardware-flow-control", action="store_true",
                        help="use RTS/CTS flow control")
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
            for letter in range(ord("A"), ord("Z") + 1):
                serial_port.WriteByte(letter)
                sys.stdout.write(chr(letter))
                sys.stdout.flush()
    except KeyboardInterrupt:
        print()
    finally:
        serial_port.Close()


if __name__ == "__main__":
    main()
