#! /usr/bin/env python3
"""Toggle the RTS and DTR lines of a serial port and check their state.

With --peer, also check that the CTS and DSR lines of a second port follow
them, which needs a null-modem cable (RTS to CTS, DTR to DSR) between the two.
Runs until Ctrl-C, or for --count cycles.
"""
import argparse
import logging
import time

import libserial


def check(port, peer, rts, dtr):
    port.SetRTS(rts)
    port.SetDTR(dtr)
    assert port.GetRTS() == rts
    assert port.GetDTR() == dtr
    if peer is not None:
        time.sleep(0.05)  # Let the lines settle.
        assert peer.GetCTS() == rts, "CTS on the peer does not follow RTS"
        assert peer.GetDSR() == dtr, "DSR on the peer does not follow DTR"
    logging.info("RTS=%d DTR=%d: OK", rts, dtr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-d", "--device", default="/dev/ttyUSB0",
                        help="serial port device (default: %(default)s)")
    parser.add_argument("-p", "--peer",
                        help="serial port at the other end of a null-modem cable")
    parser.add_argument("-c", "--count", type=int, default=0,
                        help="number of cycles; 0 runs until Ctrl-C")
    parser.add_argument("-i", "--interval", type=float, default=1.0,
                        help="seconds between changes (default: %(default)s)")
    options = parser.parse_args()

    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")

    logging.info("Opening serial port %s", options.device)
    serial_port = libserial.SerialPort(options.device)
    peer = libserial.SerialPort(options.peer) if options.peer else None

    cycle = 0
    try:
        while options.count == 0 or cycle < options.count:
            check(serial_port, peer, rts=True, dtr=False)
            time.sleep(options.interval)
            check(serial_port, peer, rts=False, dtr=True)
            time.sleep(options.interval)
            cycle += 1
    except KeyboardInterrupt:
        pass
    finally:
        serial_port.Close()
        if peer is not None:
            peer.Close()


if __name__ == "__main__":
    main()
