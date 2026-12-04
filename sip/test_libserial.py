#! /usr/bin/env python3
"""Tests for the libserial Python module that need no serial hardware.

Each test opens a SerialPort on the slave side of a pseudoterminal and talks
to it through the master side. Run it with the directory that holds the
built module on PYTHONPATH, for example:

    PYTHONPATH=build/sip python3 sip/test_libserial.py       (CMake)
    PYTHONPATH=build/sip/.libs python3 sip/test_libserial.py (Autotools)

or with "ctest -R PythonBindings" (CMake) or "make check" (Autotools) in
the build directory.
"""

import os
import select
import sys
import threading
import time
import tty
import unittest

import libserial


class PseudoterminalTestCase(unittest.TestCase):

    def setUp(self):
        self.master, slave = os.openpty()
        self.slave_name = os.ttyname(slave)
        # Put the slave side in raw mode before LibSerial opens it, so that
        # the bytes written by the tests are not altered by line discipline.
        tty.setraw(slave)
        os.close(slave)
        # tearDown() does not run if setUp() fails, so close the master side
        # here if the port cannot be opened.
        try:
            self.port = libserial.SerialPort(self.slave_name)
        except BaseException:
            os.close(self.master)
            raise

    def tearDown(self):
        if self.port.IsOpen():
            self.port.Close()
        os.close(self.master)

    def read_master(self, count, timeout=2.0):
        """Read count bytes written to the port from the master side."""
        data = b""
        while len(data) < count:
            ready, _, _ = select.select([self.master], [], [], timeout)
            if not ready:
                break
            data += os.read(self.master, count - len(data))
        return data


class OpenCloseTests(PseudoterminalTestCase):

    def test_open_on_construction(self):
        self.assertTrue(self.port.IsOpen())
        self.assertGreaterEqual(self.port.GetFileDescriptor(), 0)

    def test_close_and_reopen(self):
        self.port.Close()
        self.assertFalse(self.port.IsOpen())
        self.port.Open(self.slave_name)
        self.assertTrue(self.port.IsOpen())

    def test_open_with_keywords(self):
        self.port.Close()
        self.port.Open(fileName=self.slave_name, exclusive=False)
        self.assertTrue(self.port.IsOpen())

    def test_default_constructor(self):
        port = libserial.SerialPort()
        self.assertFalse(port.IsOpen())

    def test_constructor_with_settings(self):
        # A pseudoterminal always uses 8 data bits and no parity, so only
        # the other settings can be checked here.
        self.port.Close()
        port = libserial.SerialPort(self.slave_name,
                                    libserial.BaudRate.BAUD_9600,
                                    libserial.CharacterSize.CHAR_SIZE_8,
                                    libserial.FlowControl.FLOW_CONTROL_SOFTWARE,
                                    libserial.Parity.PARITY_NONE,
                                    libserial.StopBits.STOP_BITS_2)
        self.assertEqual(port.GetBaudRate(), libserial.BaudRate.BAUD_9600)
        self.assertEqual(port.GetFlowControl(), libserial.FlowControl.FLOW_CONTROL_SOFTWARE)
        self.assertEqual(port.GetStopBits(), libserial.StopBits.STOP_BITS_2)
        port.Close()

    def test_constructor_exclusive_keyword(self):
        self.port.Close()
        port = libserial.SerialPort(self.slave_name, exclusive=False)
        self.assertTrue(port.IsOpen())
        self.assertEqual(port.GetBaudRate(), libserial.BaudRate.BAUD_DEFAULT)
        port.Close()

    def test_open_file_descriptor(self):
        self.port.Close()
        fd = os.open(self.slave_name, os.O_RDWR | os.O_NOCTTY)
        port = libserial.SerialPort()
        try:
            # LibSerial works on a duplicate of the descriptor.
            port.OpenFileDescriptor(fd)
            self.assertTrue(port.IsOpen())
            self.assertGreaterEqual(port.GetFileDescriptor(), 0)
            port.Close()
        finally:
            os.close(fd)


class ExceptionTests(PseudoterminalTestCase):

    def test_already_open(self):
        with self.assertRaises(libserial.AlreadyOpen):
            self.port.Open(self.slave_name)
        self.assertTrue(issubclass(libserial.AlreadyOpen, RuntimeError))

    def test_not_open(self):
        self.port.Close()
        with self.assertRaises(libserial.NotOpen):
            self.port.Write(b"x")
        with self.assertRaises(libserial.NotOpen):
            self.port.GetBaudRate()

    def test_open_failed(self):
        port = libserial.SerialPort()
        with self.assertRaises(libserial.OpenFailed) as context:
            port.Open("/dev/libserial-no-such-port")
        self.assertIsInstance(context.exception, OSError)

    def test_read_timeout(self):
        with self.assertRaises(libserial.ReadTimeout) as context:
            self.port.Read(1, 50)
        self.assertIsInstance(context.exception, TimeoutError)
        with self.assertRaises(libserial.ReadTimeout):
            self.port.ReadByte(50)
        with self.assertRaises(libserial.ReadTimeout):
            self.port.ReadLine(msTimeout=50)

    def test_invalid_argument_is_value_error(self):
        # LibSerial throws std::invalid_argument for an unknown modem line.
        with self.assertRaises(ValueError):
            self.port.SetModemControlLine(9999, True)

    def test_other_errors_are_runtime_errors(self):
        # tcsetattr() rejects BAUD_INVALID, which LibSerial reports with a
        # plain std::runtime_error.
        with self.assertRaises(RuntimeError) as context:
            self.port.SetBaudRate(libserial.BaudRate.BAUD_INVALID)
        self.assertNotIsInstance(context.exception, libserial.NotOpen)

    @unittest.skipUnless(sys.maxsize > 2**62, "needs a 64-bit size_t")
    def test_allocation_failure_is_memory_error(self):
        # Reading 2**62 bytes needs a buffer larger than the address space.
        with self.assertRaises(MemoryError):
            self.port.Read(2**62, 1)

    def test_wrong_argument_type(self):
        with self.assertRaises(TypeError):
            self.port.SetBaudRate(9600)
        with self.assertRaises(TypeError):
            self.port.Write(42)


class SettingsTests(PseudoterminalTestCase):

    def test_baud_rate(self):
        for baud_rate in (libserial.BaudRate.BAUD_1200,
                          libserial.BaudRate.BAUD_115200,
                          libserial.BaudRate.BAUD_230400):
            self.port.SetBaudRate(baud_rate)
            self.assertEqual(self.port.GetBaudRate(), baud_rate)

    def test_default_aliases(self):
        self.assertEqual(libserial.BaudRate.BAUD_DEFAULT, libserial.BaudRate.BAUD_115200)
        self.assertEqual(libserial.CharacterSize.CHAR_SIZE_DEFAULT,
                         libserial.CharacterSize.CHAR_SIZE_8)
        self.assertEqual(libserial.FlowControl.FLOW_CONTROL_DEFAULT,
                         libserial.FlowControl.FLOW_CONTROL_NONE)
        self.assertEqual(libserial.Parity.PARITY_DEFAULT, libserial.Parity.PARITY_NONE)
        self.assertEqual(libserial.StopBits.STOP_BITS_DEFAULT, libserial.StopBits.STOP_BITS_1)

    def test_default_parameters(self):
        # Opening the port already applies the defaults, so change some
        # settings first; otherwise the test passes even if the call does
        # nothing.
        self.port.SetBaudRate(libserial.BaudRate.BAUD_9600)
        self.port.SetFlowControl(libserial.FlowControl.FLOW_CONTROL_SOFTWARE)
        self.port.SetStopBits(libserial.StopBits.STOP_BITS_2)
        self.assertEqual(self.port.GetBaudRate(), libserial.BaudRate.BAUD_9600)

        self.port.SetDefaultSerialPortParameters()
        self.assertEqual(self.port.GetBaudRate(), libserial.BaudRate.BAUD_DEFAULT)
        self.assertEqual(self.port.GetCharacterSize(), libserial.CharacterSize.CHAR_SIZE_DEFAULT)
        self.assertEqual(self.port.GetFlowControl(), libserial.FlowControl.FLOW_CONTROL_DEFAULT)
        self.assertEqual(self.port.GetParity(), libserial.Parity.PARITY_DEFAULT)
        self.assertEqual(self.port.GetStopBits(), libserial.StopBits.STOP_BITS_DEFAULT)

    def test_flow_control(self):
        for flow_control in (libserial.FlowControl.FLOW_CONTROL_SOFTWARE,
                             libserial.FlowControl.FLOW_CONTROL_NONE):
            self.port.SetFlowControl(flow_control)
            self.assertEqual(self.port.GetFlowControl(), flow_control)

    def test_vmin_vtime(self):
        self.port.SetVMin(5)
        self.port.SetVTime(7)
        self.assertEqual(self.port.GetVMin(), 5)
        self.assertEqual(self.port.GetVTime(), 7)

    def test_blocking_status(self):
        self.port.SetSerialPortBlockingStatus(False)
        self.assertFalse(self.port.GetSerialPortBlockingStatus())
        self.port.SetSerialPortBlockingStatus(True)
        self.assertTrue(self.port.GetSerialPortBlockingStatus())

    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux only")
    def test_available_serial_ports(self):
        ports = self.port.GetAvailableSerialPorts()
        self.assertIsInstance(ports, list)
        for name in ports:
            self.assertIsInstance(name, str)


class ReadWriteTests(PseudoterminalTestCase):

    def test_write_bytes(self):
        data = bytes(range(256))
        self.port.Write(data)
        self.port.DrainWriteBuffer()
        self.assertEqual(self.read_master(len(data)), data)

    def test_write_bytearray_and_memoryview(self):
        self.port.Write(bytearray(b"abc"))
        self.port.Write(memoryview(b"def"))
        self.assertEqual(self.read_master(6), b"abcdef")

    def test_write_str(self):
        self.port.Write("héllo")
        self.assertEqual(self.read_master(6), "héllo".encode("utf-8"))

    def test_write_byte(self):
        self.port.WriteByte(0x41)
        self.port.WriteByte(byte=0xFF)
        self.assertEqual(self.read_master(2), b"A\xff")
        with self.assertRaises(OverflowError):
            self.port.WriteByte(256)

    def test_read_bytes(self):
        os.write(self.master, b"\x00\x01binary\xff")
        self.assertEqual(self.port.Read(9, 1000), b"\x00\x01binary\xff")

    def test_read_string(self):
        os.write(self.master, b"hello")
        self.assertEqual(self.port.ReadString(5, 1000), "hello")

    def test_read_string_keeps_undecodable_bytes(self):
        os.write(self.master, b"\xff\xfe")
        text = self.port.ReadString(2, 1000)
        self.assertEqual(text.encode("utf-8", "surrogateescape"), b"\xff\xfe")

    def test_read_byte(self):
        os.write(self.master, b"\xa5")
        self.assertEqual(self.port.ReadByte(1000), 0xA5)

    def test_read_line(self):
        os.write(self.master, b"first line\nsecond;")
        self.assertEqual(self.port.ReadLine(msTimeout=1000), "first line\n")
        self.assertEqual(self.port.ReadLine(";", 1000), "second;")

    def test_blocking_read_releases_the_gil(self):
        # The writer thread can only run while ReadByte() waits if the GIL
        # is released; otherwise the read times out.
        writer = threading.Timer(0.2, os.write, (self.master, b"q"))
        writer.start()
        try:
            self.assertEqual(self.port.ReadByte(5000), ord("q"))
        finally:
            writer.join()

    def test_data_available(self):
        self.assertFalse(self.port.IsDataAvailable())
        os.write(self.master, b"xyz")
        # Wait until the pseudoterminal has passed all three bytes on.
        deadline = time.monotonic() + 2.0
        while (self.port.GetNumberOfBytesAvailable() < 3
               and time.monotonic() < deadline):
            time.sleep(0.01)
        self.assertTrue(self.port.IsDataAvailable())
        self.assertEqual(self.port.GetNumberOfBytesAvailable(), 3)
        self.port.FlushInputBuffer()
        self.assertFalse(self.port.IsDataAvailable())


if __name__ == "__main__":
    unittest.main()
