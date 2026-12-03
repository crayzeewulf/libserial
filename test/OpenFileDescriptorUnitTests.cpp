/******************************************************************************
 * @file OpenFileDescriptorUnitTests.cpp                                      *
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
 * 3. Neither the name PX4 nor the names of its contributors may be           *
 *    used to endorse or promote products derived from this software          *
 *    without specific prior written permission.                              *
 *                                                                            *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS        *
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT          *
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS          *
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE             *
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,        *
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,       *
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS      *
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED         *
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT                *
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN          *
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE            *
 * POSSIBILITY OF SUCH DAMAGE.                                                *
 *****************************************************************************/


/**
 * Hardware-independent tests for SerialPort::OpenFileDescriptor() and
 * SerialStream::OpenFileDescriptor() (issue #40). The "caller" opens the
 * slave side of a pseudoterminal itself and hands the descriptor over;
 * the master side supplies input and receives output.
 */

#include "libserial/SerialPort.h"
#include "libserial/SerialPortConstants.h"
#include "libserial/SerialStream.h"

#include <gtest/gtest.h>

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

using namespace LibSerial ;

namespace
{
    /**
     * @brief Returns the number of descriptors open in this process.
     */
    int CountOpenDescriptors()
    {
        DIR* const fd_dir = opendir("/proc/self/fd") ;
        if (fd_dir == nullptr)
        {
            return -1 ;
        }
        int count = 0 ;
        while (readdir(fd_dir) != nullptr)
        {
            ++count ;
        }
        closedir(fd_dir) ;
        return count ;
    }

    /**
     * @brief Returns true if two sets of terminal settings are the same.
     */
    bool SameSettings(const termios& lhs, const termios& rhs)
    {
        return lhs.c_iflag == rhs.c_iflag
           and lhs.c_oflag == rhs.c_oflag
           and lhs.c_cflag == rhs.c_cflag
           and lhs.c_lflag == rhs.c_lflag
           and cfgetispeed(&lhs) == cfgetispeed(&rhs)
           and cfgetospeed(&lhs) == cfgetospeed(&rhs)
           and std::memcmp(lhs.c_cc, rhs.c_cc, sizeof(lhs.c_cc)) == 0 ;
    }

    /**
     * @brief Returns true if the descriptor has O_NONBLOCK set.
     */
    bool IsNonBlocking(const int fd)
    {
        // NOLINTNEXTLINE (cppcoreguidelines-pro-type-vararg, hicpp-signed-bitwise)
        return (fcntl(fd, F_GETFL) & O_NONBLOCK) != 0 ;
    }
} // namespace

class OpenFileDescriptorTests : public ::testing::Test
{
protected:
    /**
     * @brief Opens a pseudoterminal. mSlave is the caller's descriptor: it
     *        is opened in blocking mode and given a baud rate different
     *        from LibSerial's default so that changes are detectable.
     */
    void SetUp() override
    {
        mMaster = posix_openpt(O_RDWR | O_NOCTTY) ;
        ASSERT_GE(mMaster, 0) ;
        ASSERT_EQ(grantpt(mMaster), 0) ;
        ASSERT_EQ(unlockpt(mMaster), 0) ;

        const char* const slave_name = ptsname(mMaster) ;
        ASSERT_NE(slave_name, nullptr) ;
        mSlaveName = slave_name ;

        // NOLINTNEXTLINE (cppcoreguidelines-pro-type-vararg, hicpp-signed-bitwise)
        mSlave = open(mSlaveName.c_str(), O_RDWR | O_NOCTTY) ;
        ASSERT_GE(mSlave, 0) ;

        termios settings {} ;
        ASSERT_EQ(tcgetattr(mSlave, &settings), 0) ;
        ASSERT_EQ(cfsetspeed(&settings, B1200), 0) ;
        ASSERT_EQ(tcsetattr(mSlave, TCSANOW, &settings), 0) ;
        ASSERT_EQ(tcgetattr(mSlave, &mCallerSettings), 0) ;

        // NOLINTNEXTLINE (cppcoreguidelines-pro-type-vararg)
        mCallerFlags = fcntl(mSlave, F_GETFL) ;
        ASSERT_NE(mCallerFlags, -1) ;
        ASSERT_FALSE(IsNonBlocking(mSlave)) ;
    }

    /**
     * @brief Closes the caller's descriptor and the master.
     */
    void TearDown() override
    {
        if (mSlave >= 0)
        {
            EXPECT_EQ(close(mSlave), 0) ;
        }
        if (mMaster >= 0)
        {
            EXPECT_EQ(close(mMaster), 0) ;
        }
    }

    /**
     * @brief Expects the caller's descriptor to be open, with the flags
     *        and terminal settings it had before it was handed over.
     */
    void ExpectCallerDescriptorRestored() const
    {
        // NOLINTNEXTLINE (cppcoreguidelines-pro-type-vararg)
        EXPECT_EQ(fcntl(mSlave, F_GETFL), mCallerFlags) ;
        termios settings {} ;
        ASSERT_EQ(tcgetattr(mSlave, &settings), 0) ;
        EXPECT_TRUE(SameSettings(settings, mCallerSettings)) ;
    }

    /**
     * @brief Reads up to size bytes written to the slave from the master,
     *        waiting at most one second for data.
     */
    std::string ReadFromMaster(const size_t size) const
    {
        std::string result ;
        while (result.size() < size)
        {
            pollfd master_poll {mMaster, POLLIN, 0} ;
            if (poll(&master_poll, 1, 1000) <= 0)
            {
                break ;
            }
            char buffer[64] {} ;
            const auto count = read(mMaster, buffer, sizeof(buffer)) ;
            if (count <= 0)
            {
                break ;
            }
            result.append(buffer, static_cast<size_t>(count)) ;
        }
        return result ;
    }

    /**
     * @brief Writes data to the master, to be read from the slave.
     */
    void WriteToMaster(const std::string& data) const
    {
        ASSERT_EQ(write(mMaster, data.data(), data.size()),
                  static_cast<ssize_t>(data.size())) ;
    }

    /** @brief Pseudoterminal master. */
    int mMaster = -1 ;

    /** @brief Caller's descriptor for the pseudoterminal slave. */
    int mSlave = -1 ;

    /** @brief Name of the pseudoterminal slave. */
    std::string mSlaveName {} ;

    /** @brief File status flags of mSlave before it is handed over. */
    int mCallerFlags = -1 ;

    /** @brief Terminal settings of mSlave before it is handed over. */
    termios mCallerSettings {} ;
} ;

TEST_F(OpenFileDescriptorTests, testReadWriteThroughDuplicate)
{
    SerialPort serial_port ;
    ASSERT_NO_THROW(serial_port.OpenFileDescriptor(mSlave)) ;
    EXPECT_TRUE(serial_port.IsOpen()) ;

    // The port uses its own duplicate, not the caller's descriptor.
    EXPECT_GE(serial_port.GetFileDescriptor(), 0) ;
    EXPECT_NE(serial_port.GetFileDescriptor(), mSlave) ;

    // Like Open(): non-blocking, with the default parameters.
    EXPECT_FALSE(serial_port.GetSerialPortBlockingStatus()) ;
    EXPECT_EQ(serial_port.GetBaudRate(), BaudRate::BAUD_DEFAULT) ;

    WriteToMaster("hello\n") ;
    std::string line ;
    ASSERT_NO_THROW(serial_port.ReadLine(line, '\n', 1000)) ;
    EXPECT_EQ(line, "hello\n") ;

    serial_port.Write("ok") ;
    serial_port.DrainWriteBuffer() ;
    EXPECT_EQ(ReadFromMaster(2), "ok") ;

    serial_port.Close() ;
    EXPECT_FALSE(serial_port.IsOpen()) ;
}

TEST_F(OpenFileDescriptorTests, testCloseRestoresCallerDescriptor)
{
    const int open_descriptors = CountOpenDescriptors() ;

    SerialPort serial_port ;
    ASSERT_NO_THROW(serial_port.OpenFileDescriptor(mSlave)) ;
    EXPECT_EQ(CountOpenDescriptors(), open_descriptors + 1) ;

    // The duplicate shares the open file description, so the caller sees
    // the port's settings while it is open.
    EXPECT_TRUE(IsNonBlocking(mSlave)) ;
    termios settings {} ;
    ASSERT_EQ(tcgetattr(mSlave, &settings), 0) ;
    EXPECT_FALSE(SameSettings(settings, mCallerSettings)) ;

    serial_port.Close() ;
    EXPECT_EQ(CountOpenDescriptors(), open_descriptors) ;
    ExpectCallerDescriptorRestored() ;

    // The caller's descriptor still works.
    ASSERT_EQ(write(mSlave, "x", 1), 1) ;
    EXPECT_EQ(ReadFromMaster(1), "x") ;
}

TEST_F(OpenFileDescriptorTests, testDestructorRestoresCallerDescriptor)
{
    const int open_descriptors = CountOpenDescriptors() ;
    {
        SerialPort serial_port ;
        ASSERT_NO_THROW(serial_port.OpenFileDescriptor(mSlave)) ;
        EXPECT_TRUE(IsNonBlocking(mSlave)) ;
    }
    EXPECT_EQ(CountOpenDescriptors(), open_descriptors) ;
    ExpectCallerDescriptorRestored() ;
}

TEST_F(OpenFileDescriptorTests, testCallerMayCloseItsDescriptor)
{
    SerialPort serial_port ;
    ASSERT_NO_THROW(serial_port.OpenFileDescriptor(mSlave)) ;

    // The caller is done with its own descriptor right away.
    ASSERT_EQ(close(mSlave), 0) ;
    mSlave = -1 ;

    WriteToMaster("still here\n") ;
    std::string line ;
    ASSERT_NO_THROW(serial_port.ReadLine(line, '\n', 1000)) ;
    EXPECT_EQ(line, "still here\n") ;
    EXPECT_NO_THROW(serial_port.Close()) ;
}

TEST_F(OpenFileDescriptorTests, testReopenAfterClose)
{
    SerialPort serial_port ;
    ASSERT_NO_THROW(serial_port.OpenFileDescriptor(mSlave)) ;
    serial_port.Close() ;
    ASSERT_NO_THROW(serial_port.OpenFileDescriptor(mSlave)) ;
    EXPECT_TRUE(serial_port.IsOpen()) ;
    serial_port.Close() ;
    ExpectCallerDescriptorRestored() ;
}

TEST_F(OpenFileDescriptorTests, testAlreadyOpenThrows)
{
    SerialPort serial_port ;
    ASSERT_NO_THROW(serial_port.OpenFileDescriptor(mSlave)) ;
    const int port_descriptor = serial_port.GetFileDescriptor() ;

    EXPECT_THROW(serial_port.OpenFileDescriptor(mSlave), AlreadyOpen) ;
    EXPECT_THROW(serial_port.Open(mSlaveName), AlreadyOpen) ;
    EXPECT_EQ(serial_port.GetFileDescriptor(), port_descriptor) ;
}

TEST_F(OpenFileDescriptorTests, testExclusiveAccess)
{
    if (geteuid() == 0)
    {
        GTEST_SKIP() << "TIOCEXCL does not apply to root" ;
    }

    {
        SerialPort serial_port ;
        ASSERT_NO_THROW(serial_port.OpenFileDescriptor(mSlave, true)) ;
        SerialPort other_port ;
        EXPECT_THROW(other_port.Open(mSlaveName), OpenFailed) ;
    }

    // Exclusive access is released on close.
    SerialPort other_port ;
    EXPECT_NO_THROW(other_port.Open(mSlaveName)) ;
    other_port.Close() ;

    // Without exclusive access, others can open the device.
    SerialPort serial_port ;
    ASSERT_NO_THROW(serial_port.OpenFileDescriptor(mSlave, false)) ;
    EXPECT_NO_THROW(other_port.Open(mSlaveName, std::ios_base::in | std::ios_base::out, false)) ;
}

TEST_F(OpenFileDescriptorTests, testNonTerminalDescriptorsAreRejected)
{
    int sockets[2] {-1, -1} ;
    ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets), 0) ;
    int pipe_ends[2] {-1, -1} ;
    ASSERT_EQ(pipe(pipe_ends), 0) ;
    // NOLINTNEXTLINE (cppcoreguidelines-pro-type-vararg)
    const int null_device = open("/dev/null", O_RDWR) ;
    ASSERT_GE(null_device, 0) ;

    const int open_descriptors = CountOpenDescriptors() ;
    for (const int fd : {sockets[0], pipe_ends[0], null_device})
    {
        SCOPED_TRACE(fd) ;
        // NOLINTNEXTLINE (cppcoreguidelines-pro-type-vararg)
        const int flags = fcntl(fd, F_GETFL) ;

        SerialPort serial_port ;
        EXPECT_THROW(serial_port.OpenFileDescriptor(fd), OpenFailed) ;
        EXPECT_FALSE(serial_port.IsOpen()) ;

        // Nothing was changed or left open.
        // NOLINTNEXTLINE (cppcoreguidelines-pro-type-vararg)
        EXPECT_EQ(fcntl(fd, F_GETFL), flags) ;
        EXPECT_EQ(CountOpenDescriptors(), open_descriptors) ;
    }

    for (const int fd : {sockets[0], sockets[1], pipe_ends[0], pipe_ends[1], null_device})
    {
        EXPECT_EQ(close(fd), 0) ;
    }
}

TEST_F(OpenFileDescriptorTests, testInvalidDescriptorsAreRejected)
{
    const int closed_descriptor = dup(mSlave) ;
    ASSERT_GE(closed_descriptor, 0) ;
    ASSERT_EQ(close(closed_descriptor), 0) ;

    SerialPort serial_port ;
    EXPECT_THROW(serial_port.OpenFileDescriptor(-1), OpenFailed) ;
    EXPECT_THROW(serial_port.OpenFileDescriptor(closed_descriptor), OpenFailed) ;
    EXPECT_FALSE(serial_port.IsOpen()) ;

    // The port can still be opened afterwards.
    EXPECT_NO_THROW(serial_port.OpenFileDescriptor(mSlave)) ;
}

TEST_F(OpenFileDescriptorTests, testSerialStreamReadWrite)
{
    {
        SerialStream serial_stream ;
        ASSERT_NO_THROW(serial_stream.OpenFileDescriptor(mSlave)) ;
        EXPECT_TRUE(serial_stream.IsOpen()) ;
        EXPECT_TRUE(serial_stream.good()) ;
        EXPECT_NE(serial_stream.GetFileDescriptor(), mSlave) ;

        serial_stream << "abc" << std::flush ;
        EXPECT_EQ(ReadFromMaster(3), "abc") ;

        WriteToMaster("line\n") ;
        std::string line ;
        ASSERT_TRUE(std::getline(serial_stream, line)) ;
        EXPECT_EQ(line, "line") ;

        serial_stream.Close() ;
        EXPECT_FALSE(serial_stream.IsOpen()) ;
    }
    ExpectCallerDescriptorRestored() ;
}

TEST_F(OpenFileDescriptorTests, testSerialStreamRejectsNonTerminal)
{
    int sockets[2] {-1, -1} ;
    ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets), 0) ;

    SerialStream serial_stream ;
    EXPECT_THROW(serial_stream.OpenFileDescriptor(sockets[0]), OpenFailed) ;
    EXPECT_TRUE(serial_stream.fail()) ;
    EXPECT_FALSE(serial_stream.IsOpen()) ;

    EXPECT_EQ(close(sockets[0]), 0) ;
    EXPECT_EQ(close(sockets[1]), 0) ;
}

TEST_F(OpenFileDescriptorTests, testDuplicateIsCloseOnExec)
{
    SerialPort serial_port ;
    ASSERT_NO_THROW(serial_port.OpenFileDescriptor(mSlave)) ;

    // NOLINTNEXTLINE (cppcoreguidelines-pro-type-vararg)
    const int fd_flags = fcntl(serial_port.GetFileDescriptor(), F_GETFD) ;
    ASSERT_NE(fd_flags, -1) ;
    // NOLINTNEXTLINE (hicpp-signed-bitwise)
    EXPECT_NE(fd_flags & FD_CLOEXEC, 0) ;
}

#ifdef TIOCGEXCL
TEST_F(OpenFileDescriptorTests, testCallerExclusiveAccessIsKept)
{
    // NOLINTNEXTLINE (cppcoreguidelines-pro-type-vararg)
    ASSERT_EQ(ioctl(mSlave, TIOCEXCL), 0) ;

    {
        SerialPort serial_port ;
        ASSERT_NO_THROW(serial_port.OpenFileDescriptor(mSlave, true)) ;
        serial_port.Close() ;
    }

    // Closing the port must not release the caller's exclusive access.
    int exclusive = 0 ;
    // NOLINTNEXTLINE (cppcoreguidelines-pro-type-vararg)
    ASSERT_EQ(ioctl(mSlave, TIOCGEXCL, &exclusive), 0) ;
    EXPECT_NE(exclusive, 0) ;

    // NOLINTNEXTLINE (cppcoreguidelines-pro-type-vararg)
    EXPECT_EQ(ioctl(mSlave, TIOCNXCL), 0) ;
}
#endif

TEST_F(OpenFileDescriptorTests, testSerialStreamRetryAfterFailure)
{
    int sockets[2] {-1, -1} ;
    ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets), 0) ;

    {
        SerialStream serial_stream ;
        EXPECT_THROW(serial_stream.OpenFileDescriptor(sockets[0]), OpenFailed) ;
        EXPECT_TRUE(serial_stream.fail()) ;

        // A later successful open leaves the stream usable.
        ASSERT_NO_THROW(serial_stream.OpenFileDescriptor(mSlave)) ;
        EXPECT_TRUE(serial_stream.IsOpen()) ;
        EXPECT_TRUE(serial_stream.good()) ;

        serial_stream << "xyz" << std::flush ;
        EXPECT_EQ(ReadFromMaster(3), "xyz") ;
    }

    EXPECT_EQ(close(sockets[0]), 0) ;
    EXPECT_EQ(close(sockets[1]), 0) ;
    ExpectCallerDescriptorRestored() ;
}
