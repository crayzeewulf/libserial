/******************************************************************************
 * @file AvailablePortsUnitTests.cpp                                          *
 * @copyright (C) 2004-2026 LibSerial Development Team. All rights reserved.  *
 * crayzeewulf@gmail.com                                                      *
 *                                                                            *
 * Redistribution and use in source and binary forms, with or without         *
 * modification, are permitted provided that the following conditions         *
 * are met:                                                                   *
 *                                                                            *
 * 1. Redistributions of source code must retain the above copyright          *
 *    notice, this list of conditions and the following disclaimer.           *
 * 2. Redistributions in binary form must reproduce the above copyright       *
 *    notice, this list of conditions and the following disclaimer in         *
 *    the documentation and/or other materials provided with the              *
 *    distribution.                                                           *
 * 3. Neither the name LibSerial nor the names of its contributors may be     *
 *    used to endorse or promote products derived from this software          *
 *    without specific prior written permission.                              *
 *                                                                            *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS        *
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT          *
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS          *
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE             *
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,        *
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,       *
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;           *
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER           *
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT         *
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN          *
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE            *
 * POSSIBILITY OF SUCH DAMAGE.                                                *
 *****************************************************************************/

/**
 * @brief Deterministic, hardware-independent tests for
 *        SerialPort::GetAvailableSerialPorts().
 *
 * The UnitTests executable is linked with --wrap=open and --wrap=ioctl on
 * Linux (see test/CMakeLists.txt), so every open() and ioctl() call made by
 * LibSerial goes through __wrap_open() and __wrap_ioctl() below. They pass
 * straight through to the real functions unless a test has armed a fake
 * device table, in which case /dev/ttyS*, /dev/ttyACM* and /dev/ttyUSB* are
 * replaced by the fake devices and their TIOCGSERIAL results.
 */

#ifdef __linux__

#include <libserial/SerialPort.h>

#include <cerrno>
#include <cstdarg>
#include <fcntl.h>
#include <gtest/gtest.h>
#include <linux/serial.h>
#include <algorithm>
#include <map>
#include <utility>
#include <string>
#include <sys/ioctl.h>
#include <unistd.h>
#include <vector>

extern "C"
{
    int __real_open(const char* pathname, int flags, ...) ;   // NOLINT
    int __real_ioctl(int fd, unsigned long request, ...) ;    // NOLINT
    int __wrap_open(const char* pathname, int flags, ...) ;   // NOLINT
    int __wrap_ioctl(int fd, unsigned long request, ...) ;    // NOLINT
}

namespace
{
    /**
     * @brief How a fake serial device answers TIOCGSERIAL.
     */
    struct FakeDevice
    {
        /** @brief True if TIOCGSERIAL should fail with ENOTTY. */
        bool tiocgserial_fails = false ;

        /** @brief The port type TIOCGSERIAL reports when it succeeds. */
        int port_type = PORT_UNKNOWN ;
    } ;

    /**
     * @brief State shared between the tests and the interceptors.
     */
    struct Interception
    {
        /** @brief True while a test's fake device table is in use. */
        bool armed = false ;

        /** @brief Fake devices by path. Paths not listed do not exist. */
        std::map<std::string, FakeDevice> devices {} ;

        /**
         * @brief Descriptors handed out for fake devices, in order. A list,
         *        not a map, because descriptor numbers are reused after
         *        close().
         */
        std::vector<std::pair<int, std::string>> opened {} ;

        /** @brief Number of TIOCGSERIAL calls answered by the fakes. */
        int tiocgserial_calls = 0 ;
    } ;

    Interception g_interception {} ;

    bool IsScannedDevicePath(const std::string& path)
    {
        for (const char* prefix : {"/dev/ttyS", "/dev/ttyACM", "/dev/ttyUSB"})
        {
            if (path.rfind(prefix, 0) == 0)
            {
                return true ;
            }
        }
        return false ;
    }

    bool IsDescriptorOpen(const int fd)
    {
        return fcntl(fd, F_GETFD) != -1 ; // NOLINT (hicpp-vararg)
    }
} // namespace

extern "C" int __wrap_open(const char* pathname, int flags, ...) // NOLINT
{
    mode_t mode = 0 ;
    if ((flags & O_CREAT) != 0 or (flags & O_TMPFILE) == O_TMPFILE) // NOLINT (hicpp-signed-bitwise)
    {
        va_list args ;
        va_start(args, flags) ;
        mode = va_arg(args, mode_t) ;
        va_end(args) ;
    }

    if (g_interception.armed and IsScannedDevicePath(pathname))
    {
        const auto device = g_interception.devices.find(pathname) ;
        if (device == g_interception.devices.end())
        {
            errno = ENOENT ;
            return -1 ;
        }

        // Back each fake device with a real descriptor, so that closing it
        // and checking whether it is still open behave as for a real device.
        const int fd = __real_open("/dev/null", O_RDWR) ; // NOLINT (hicpp-signed-bitwise)
        if (fd >= 0)
        {
            g_interception.opened.emplace_back(fd, pathname) ;
        }
        return fd ;
    }

    return __real_open(pathname, flags, mode) ;
}

extern "C" int __wrap_ioctl(int fd, unsigned long request, ...) // NOLINT
{
    // LibSerial calls ioctl() with no third argument for TIOCEXCL and
    // TIOCNXCL. Forward those before touching the variadic arguments, so a
    // missing argument is never read.
    if (request == TIOCEXCL or request == TIOCNXCL)
    {
        return __real_ioctl(fd, request) ;
    }

    // Every other request LibSerial makes (FIONREAD, TIOCGSERIAL, TIOCMGET,
    // TIOCMBIS, TIOCMBIC) takes one pointer argument; forward it unchanged.
    va_list args ;
    va_start(args, request) ;
    void* const argument = va_arg(args, void*) ;
    va_end(args) ;

    if (g_interception.armed and request == TIOCGSERIAL)
    {
        // The most recent fake device opened with this descriptor number.
        const auto opened = std::find_if(g_interception.opened.rbegin(),
                                         g_interception.opened.rend(),
                                         [fd](const std::pair<int, std::string>& entry)
                                         { return entry.first == fd ; }) ;
        if (opened != g_interception.opened.rend())
        {
            ++g_interception.tiocgserial_calls ;
            const auto& device = g_interception.devices.at(opened->second) ;
            if (device.tiocgserial_fails)
            {
                errno = ENOTTY ;
                return -1 ;
            }
            auto* const serial_info = static_cast<serial_struct*>(argument) ;
            *serial_info = serial_struct {} ;
            serial_info->type = device.port_type ;
            return 0 ;
        }
    }

    return __real_ioctl(fd, request, argument) ;
}

/**
 * @brief Arms the interceptors with a fake device table for one test.
 */
class AvailablePortsTests : public ::testing::Test
{
protected:
    /**
     * @brief Replaces the scanned devices with the given fakes and returns
     *        the result of GetAvailableSerialPorts().
     */
    std::vector<std::string> Scan(const std::map<std::string, FakeDevice>& devices)
    {
        g_interception = Interception {} ;
        g_interception.devices = devices ;
        g_interception.armed = true ;

        std::vector<std::string> ports ;
        EXPECT_NO_THROW(ports = mSerialPort.GetAvailableSerialPorts()) ;

        g_interception.armed = false ;
        return ports ;
    }

    /**
     * @brief Expects that interception took place and that every descriptor
     *        opened for a fake device has been closed.
     */
    void ExpectAllFakeDescriptorsClosed()
    {
        EXPECT_EQ(g_interception.opened.size(), g_interception.devices.size())
            << "open() was not intercepted; is UnitTests linked with --wrap=open?" ;
        EXPECT_GT(g_interception.tiocgserial_calls, 0)
            << "ioctl() was not intercepted; is UnitTests linked with --wrap=ioctl?" ;

        // Descriptor numbers are reused after close(), so check each number
        // once and name the device that used it last.
        std::map<int, std::string> last_device_for_descriptor ;
        for (const auto& opened : g_interception.opened)
        {
            last_device_for_descriptor[opened.first] = opened.second ;
        }
        for (const auto& entry : last_device_for_descriptor)
        {
            EXPECT_FALSE(IsDescriptorOpen(entry.first))
                << "descriptor " << entry.first << " (last opened for "
                << entry.second << ") was leaked" ;
        }
    }

    void TearDown() override
    {
        g_interception = Interception {} ;
    }

    /** @brief The serial port object under test. It is never opened. */
    LibSerial::SerialPort mSerialPort {} ;
} ;

TEST_F(AvailablePortsTests, testTiocgserialFailureSkipsDeviceAndClosesIt)
{
    // A device that fails TIOCGSERIAL must be closed and skipped, and the
    // devices after it must still be listed.
    const auto ports = Scan({{"/dev/ttyUSB0", {true, PORT_UNKNOWN}},
                             {"/dev/ttyUSB1", {false, PORT_UNKNOWN}},
                             {"/dev/ttyACM0", {false, PORT_UNKNOWN}}}) ;

    EXPECT_EQ(ports, (std::vector<std::string> {"/dev/ttyACM0", "/dev/ttyUSB1"})) ;
    ExpectAllFakeDescriptorsClosed() ;
}

TEST_F(AvailablePortsTests, testDescriptorZeroIsProbedAndClosed)
{
    // Make descriptor 0 the lowest free descriptor, so the first fake device
    // opened gets it. Standard input may already be closed, for example when
    // the tests are run with <&-, so only save and restore it if it is open.
    const bool stdin_was_open = IsDescriptorOpen(STDIN_FILENO) ;
    int saved_stdin = -1 ;
    if (stdin_was_open)
    {
        saved_stdin = dup(STDIN_FILENO) ;
        ASSERT_GE(saved_stdin, 0) ;
        ASSERT_EQ(close(STDIN_FILENO), 0) ;
    }

    const auto ports = Scan({{"/dev/ttyUSB0", {false, PORT_UNKNOWN}}}) ;
    const bool zero_was_used = std::any_of(g_interception.opened.begin(),
                                           g_interception.opened.end(),
                                           [](const std::pair<int, std::string>& entry)
                                           { return entry.first == STDIN_FILENO ; }) ;
    const bool zero_left_open = IsDescriptorOpen(STDIN_FILENO) ;

    // Restore standard input before checking, so a failure here cannot
    // affect other tests.
    if (zero_left_open)
    {
        close(STDIN_FILENO) ;
    }
    if (stdin_was_open)
    {
        ASSERT_EQ(dup2(saved_stdin, STDIN_FILENO), STDIN_FILENO) ;
        close(saved_stdin) ;
    }

    ASSERT_TRUE(zero_was_used) << "the fake device did not get descriptor 0" ;
    EXPECT_FALSE(zero_left_open) << "descriptor 0 was leaked" ;
    EXPECT_EQ(ports, (std::vector<std::string> {"/dev/ttyUSB0"})) ;
}

TEST_F(AvailablePortsTests, testMissingDevicesAreSkipped)
{
    // Only the devices that exist are listed, in scan order.
    const auto ports = Scan({{"/dev/ttyUSB3", {false, PORT_UNKNOWN}},
                             {"/dev/ttyACM1", {false, PORT_UNKNOWN}}}) ;

    EXPECT_EQ(ports, (std::vector<std::string> {"/dev/ttyACM1", "/dev/ttyUSB3"})) ;
    ExpectAllFakeDescriptorsClosed() ;
}

TEST_F(AvailablePortsTests, testTtySPlaceholdersAreSkipped)
{
    // /dev/ttyS* nodes with no UART detected report PORT_UNKNOWN and are
    // skipped. USB serial drivers commonly report PORT_UNKNOWN for real
    // devices, so /dev/ttyUSB* and /dev/ttyACM* are listed regardless.
    const auto ports = Scan({{"/dev/ttyS0", {false, PORT_UNKNOWN}},
                             {"/dev/ttyS1", {false, PORT_16550A}},
                             {"/dev/ttyS2", {false, PORT_UNKNOWN}},
                             {"/dev/ttyACM0", {false, PORT_UNKNOWN}},
                             {"/dev/ttyUSB0", {false, PORT_UNKNOWN}}}) ;

    EXPECT_EQ(ports, (std::vector<std::string> {"/dev/ttyS1",
                                                "/dev/ttyACM0",
                                                "/dev/ttyUSB0"})) ;
    ExpectAllFakeDescriptorsClosed() ;
}

#endif // __linux__
