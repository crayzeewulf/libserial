/******************************************************************************
 * @file ConstCorrectnessUnitTests.cpp                                        *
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
 * Hardware-independent checks that every query method of SerialPort,
 * SerialStreamBuf and SerialStream that does not change the object can be
 * called through a const reference. These are compile-time checks first: if
 * one of these methods loses its const qualifier, this file stops compiling.
 * The values are also checked against an open pseudoterminal.
 */

#include "libserial/SerialPort.h"
#include "libserial/SerialPortConstants.h"
#include "libserial/SerialStream.h"
#include "libserial/SerialStreamBuf.h"

#include <gtest/gtest.h>

#include <cstdlib>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <sys/ioctl.h>
#include <unistd.h>

using namespace LibSerial ;

namespace
{
    /** @brief How long to wait for a queued byte to reach the slave. */
    constexpr int QUEUED_BYTE_TIMEOUT_MS = 1000 ;
} // namespace

class ConstCorrectnessTests : public ::testing::Test
{
protected:
    /**
     * @brief Opens a pseudoterminal. Each test opens its slave, mSlaveName.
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
    }

    /**
     * @brief Closes the pseudoterminal master.
     */
    void TearDown() override
    {
        if (mMaster >= 0)
        {
            EXPECT_EQ(close(mMaster), 0) ;
        }
    }

    /**
     * @brief Writes one byte to the master and waits until it can be read
     *        from slaveDescriptor, the slave opened by the test.
     */
    void QueueOneByte(const int slaveDescriptor) const
    {
        ASSERT_EQ(write(mMaster, "x", 1), 1) ;
        pollfd slave_poll {slaveDescriptor, POLLIN, 0} ;
        ASSERT_EQ(poll(&slave_poll, 1, QUEUED_BYTE_TIMEOUT_MS), 1) ;
        ASSERT_NE(slave_poll.revents & POLLIN, 0) ;
    }

    /** @brief Pseudoterminal master. */
    int mMaster = -1 ;

    /** @brief Name of the pseudoterminal slave. */
    std::string mSlaveName {} ;
} ;

TEST_F(ConstCorrectnessTests, testSerialPortQueriesAreConst)
{
    SerialPort serial_port ;
    serial_port.Open(mSlaveName) ;
    QueueOneByte(serial_port.GetFileDescriptor()) ;

    const SerialPort& port = serial_port ;
    EXPECT_TRUE(port.IsOpen()) ;
    EXPECT_TRUE(port.IsDataAvailable()) ;
    EXPECT_EQ(port.GetNumberOfBytesAvailable(), 1) ;
    EXPECT_EQ(port.GetBaudRate(), BaudRate::BAUD_DEFAULT) ;
    EXPECT_EQ(port.GetCharacterSize(), CharacterSize::CHAR_SIZE_DEFAULT) ;
    EXPECT_EQ(port.GetFlowControl(), FlowControl::FLOW_CONTROL_DEFAULT) ;
    EXPECT_EQ(port.GetParity(), Parity::PARITY_DEFAULT) ;
    EXPECT_EQ(port.GetStopBits(), StopBits::STOP_BITS_DEFAULT) ;
    EXPECT_GE(port.GetVMin(), 0) ;
    EXPECT_GE(port.GetVTime(), 0) ;
    EXPECT_GE(port.GetFileDescriptor(), 0) ;
    EXPECT_FALSE(port.GetSerialPortBlockingStatus()) ;

    // A pseudoterminal has no modem control lines, so these report an
    // error, but they must still be callable on a const port.
    EXPECT_ANY_THROW(port.GetDTR()) ;
    EXPECT_ANY_THROW(port.GetRTS()) ;
    EXPECT_ANY_THROW(port.GetCTS()) ;
    EXPECT_ANY_THROW(port.GetDSR()) ;
    EXPECT_ANY_THROW(port.GetModemControlLine(TIOCM_CTS)) ;

#ifdef __linux__
    EXPECT_NO_THROW(port.GetAvailableSerialPorts()) ;
#endif
}

TEST_F(ConstCorrectnessTests, testSerialStreamBufQueriesAreConst)
{
    SerialStreamBuf serial_stream_buf ;
    serial_stream_buf.Open(mSlaveName) ;
    QueueOneByte(serial_stream_buf.GetFileDescriptor()) ;

    const SerialStreamBuf& buffer = serial_stream_buf ;
    EXPECT_TRUE(buffer.IsOpen()) ;
    EXPECT_TRUE(buffer.IsDataAvailable()) ;
    EXPECT_EQ(buffer.GetNumberOfBytesAvailable(), 1) ;
    EXPECT_EQ(buffer.GetBaudRate(), BaudRate::BAUD_DEFAULT) ;
    EXPECT_EQ(buffer.GetCharacterSize(), CharacterSize::CHAR_SIZE_DEFAULT) ;
    EXPECT_EQ(buffer.GetFlowControl(), FlowControl::FLOW_CONTROL_DEFAULT) ;
    EXPECT_EQ(buffer.GetParity(), Parity::PARITY_DEFAULT) ;
    EXPECT_EQ(buffer.GetStopBits(), StopBits::STOP_BITS_DEFAULT) ;
    EXPECT_GE(buffer.GetVMin(), 0) ;
    EXPECT_GE(buffer.GetVTime(), 0) ;
    EXPECT_GE(buffer.GetFileDescriptor(), 0) ;
    EXPECT_ANY_THROW(buffer.GetDTR()) ;
    EXPECT_ANY_THROW(buffer.GetRTS()) ;
    EXPECT_ANY_THROW(buffer.GetCTS()) ;
    EXPECT_ANY_THROW(buffer.GetDSR()) ;

#ifdef __linux__
    EXPECT_NO_THROW(buffer.GetAvailableSerialPorts()) ;
#endif
}

TEST_F(ConstCorrectnessTests, testSerialStreamIsOpenIsConst)
{
    SerialStream serial_stream ;
    const SerialStream& closed_stream = serial_stream ;
    EXPECT_FALSE(closed_stream.IsOpen()) ;

    serial_stream.Open(mSlaveName) ;
    const SerialStream& stream = serial_stream ;
    EXPECT_TRUE(stream.IsOpen()) ;

    // IsOpen() leaves the stream state alone.
    EXPECT_TRUE(stream.good()) ;
}
