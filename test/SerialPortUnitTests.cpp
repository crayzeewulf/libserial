/******************************************************************************
 * @file SerialPortUnitTests.cpp                                              *
 * @copyright (C) 2004-2018 LibSerial Development Team. All rights reserved.  *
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

#include "SerialPortUnitTests.h"
#include "UnitTests.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fcntl.h>
#include <future>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace LibSerial;

SerialPortUnitTests::SerialPortUnitTests()
{
    // Empty
}

SerialPortUnitTests::~SerialPortUnitTests()
{
    // Empty
}

void
SerialPortUnitTests::testSerialPortConstructors()
{
    SerialPort serialPort3(SERIAL_PORT_1) ;
    SerialPort serialPort4(SERIAL_PORT_2,
                           BaudRate::BAUD_9600,
                           CharacterSize::CHAR_SIZE_7,
                           FlowControl::FLOW_CONTROL_HARDWARE,
                           Parity::PARITY_EVEN,
                           StopBits::STOP_BITS_2) ;

    ASSERT_TRUE(serialPort3.IsOpen()) ;
    ASSERT_TRUE(serialPort4.IsOpen()) ;
    
    ASSERT_EQ(serialPort4.GetBaudRate(),      BaudRate::BAUD_9600) ;
    ASSERT_EQ(serialPort4.GetCharacterSize(), CharacterSize::CHAR_SIZE_7) ;
    ASSERT_EQ(serialPort4.GetFlowControl(),   FlowControl::FLOW_CONTROL_HARDWARE) ;
    ASSERT_EQ(serialPort4.GetParity(),        Parity::PARITY_EVEN) ;
    ASSERT_EQ(serialPort4.GetStopBits(),      StopBits::STOP_BITS_2) ;
    
    serialPort3.Close() ;
    serialPort4.Close() ;

    ASSERT_FALSE(serialPort3.IsOpen()) ;
    ASSERT_FALSE(serialPort4.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortMoveConstruction()
{
    // Create an instance of SerialPort
    SerialPort origSerialPort {SERIAL_PORT_1} ;
    ASSERT_TRUE(origSerialPort.IsOpen()) ;

    // Cache settings of origSerialPort before we move it
    const auto origBaudRate    = origSerialPort.GetBaudRate() ;
    const auto origCharSize    = origSerialPort.GetCharacterSize() ;
    const auto origFlowControl = origSerialPort.GetFlowControl() ;
    const auto origParity      = origSerialPort.GetParity() ;
    const auto origStopBits    = origSerialPort.GetStopBits() ;

    // Create another instance by move construction.
    auto movedSerialPort {std::move(origSerialPort)} ; 
    //
    // :IMPORTANT: origSerialPort is no longer valid at this point.  Using
    // origSerialPort after this will cause segmentation fault.
    //
    ASSERT_TRUE(movedSerialPort.IsOpen()) ;

    ASSERT_EQ(movedSerialPort.GetBaudRate(),      origBaudRate) ;
    ASSERT_EQ(movedSerialPort.GetCharacterSize(), origCharSize) ;
    ASSERT_EQ(movedSerialPort.GetFlowControl(),   origFlowControl) ;
    ASSERT_EQ(movedSerialPort.GetParity(),        origParity) ;
    ASSERT_EQ(movedSerialPort.GetStopBits(),      origStopBits) ;

    //
    // :TODO: Add a method to retrieve the serial port device name of a
    // SerialPort intance. Then we can use the following test:
    //
    // ASSERT_EQ(movedSerialPort.GetDeviceFileName(), SERIAL_PORT_1) ;
    // ASSERT_EQ(origSerialPort.GetDeviceFileName(), "") ;
    //
}

void
SerialPortUnitTests::testSerialPortMoveAssignment()
{
    // Create an instance of SerialPort.
    SerialPort origSerialPort {SERIAL_PORT_1} ;
    ASSERT_TRUE(origSerialPort.IsOpen()) ;

    // Cache settings of origSerialPort before we move it
    const auto origBaudRate    = origSerialPort.GetBaudRate() ;
    const auto origCharSize    = origSerialPort.GetCharacterSize() ;
    const auto origFlowControl = origSerialPort.GetFlowControl() ;
    const auto origParity      = origSerialPort.GetParity() ;
    const auto origStopBits    = origSerialPort.GetStopBits() ;

    // Create another instance using default constructor.
    SerialPort movedSerialPort ;

    // Move assign origSerialPort to movedSerialPort
    movedSerialPort = std::move(origSerialPort) ;
    //
    // :IMPORTANT: origSerialPort is no longer valid at this point.  Using
    // origSerialPort after this will cause segmentation fault.
    //
    ASSERT_TRUE(movedSerialPort.IsOpen()) ;

    ASSERT_EQ(movedSerialPort.GetBaudRate(),      origBaudRate) ;
    ASSERT_EQ(movedSerialPort.GetCharacterSize(), origCharSize) ;
    ASSERT_EQ(movedSerialPort.GetFlowControl(),   origFlowControl) ;
    ASSERT_EQ(movedSerialPort.GetParity(),        origParity) ;
    ASSERT_EQ(movedSerialPort.GetStopBits(),      origStopBits) ;

    //
    // :TODO: Add a method to retrieve the serial port device name of a
    // SerialPort intance. Then we can use the following test:
    //
    // ASSERT_EQ(movedSerialPort.GetDeviceFileName(), SERIAL_PORT_1) ;
    // ASSERT_EQ(origSerialPort.GetDeviceFileName(), "") ;
    //
}

void
SerialPortUnitTests::testSerialPortOpenClose()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    SerialPort serialPort3;
    SerialPort serialPort4;

    ASSERT_FALSE(serialPort3.IsOpen()) ;
    ASSERT_FALSE(serialPort4.IsOpen()) ;

    bool exclusiveUseTestPass = false;

    try
    {
        serialPort3.Open(SERIAL_PORT_1) ;
        serialPort4.Open(SERIAL_PORT_2) ;
    }
    catch (...)
    {
        exclusiveUseTestPass = true;
    }

    ASSERT_TRUE(exclusiveUseTestPass) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortDrainWriteBuffer()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    serialPort1.FlushIOBuffers() ;
    serialPort2.FlushIOBuffers() ;

    serialPort1.Write(writeString1) ;
    serialPort2.Write(writeString2) ;

    ASSERT_FALSE(serialPort1.IsDataAvailable()) ;
    ASSERT_FALSE(serialPort2.IsDataAvailable()) ;

    serialPort1.DrainWriteBuffer() ;
    serialPort2.DrainWriteBuffer() ;

    // Allow time for the read buffers to show that data is available.
    usleep(readBufferDelay) ;

    ASSERT_TRUE(serialPort1.IsDataAvailable()) ;
    ASSERT_TRUE(serialPort2.IsDataAvailable()) ;

    serialPort1.FlushIOBuffers() ;
    serialPort2.FlushIOBuffers() ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortFlushInputBuffer()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    serialPort1.FlushInputBuffer() ;
    serialPort2.FlushInputBuffer() ;

    ASSERT_FALSE(serialPort1.IsDataAvailable()) ;
    ASSERT_FALSE(serialPort2.IsDataAvailable()) ;

    char writeByte = 'A';

    serialPort1.WriteByte(writeByte) ;
    serialPort2.WriteByte(writeByte) ;

    serialPort1.DrainWriteBuffer() ;
    serialPort2.DrainWriteBuffer() ;

    // Allow time for the read buffers to show that data is available.
    usleep(readBufferDelay) ;

    ASSERT_TRUE(serialPort1.IsDataAvailable()) ;
    ASSERT_TRUE(serialPort2.IsDataAvailable()) ;

    serialPort1.FlushInputBuffer() ;
    serialPort2.FlushInputBuffer() ;

    ASSERT_FALSE(serialPort1.IsDataAvailable()) ;
    ASSERT_FALSE(serialPort2.IsDataAvailable()) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortFlushOutputBuffer()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    serialPort1.FlushInputBuffer() ;
    serialPort2.FlushInputBuffer() ;

    ASSERT_FALSE(serialPort1.IsDataAvailable()) ;
    ASSERT_FALSE(serialPort2.IsDataAvailable()) ;

    char writeByte = 'A';
    
    serialPort1.WriteByte(writeByte) ;
    serialPort1.FlushOutputBuffer() ;

    serialPort2.WriteByte(writeByte) ;
    serialPort2.FlushOutputBuffer() ;

    ASSERT_FALSE(serialPort1.IsDataAvailable()) ;
    ASSERT_FALSE(serialPort2.IsDataAvailable()) ;

    serialPort1.Close() ;
    serialPort2.Close() ;
    
    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortFlushIOBuffers()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    char writeByte = 'a';

    serialPort1.WriteByte(writeByte) ;
    serialPort1.FlushIOBuffers() ;

    ASSERT_FALSE(serialPort2.IsDataAvailable()) ;

    serialPort2.WriteByte(writeByte) ;
    serialPort2.FlushIOBuffers() ;

    ASSERT_FALSE(serialPort1.IsDataAvailable()) ;

    serialPort1.WriteByte(writeByte) ;
    serialPort2.WriteByte(writeByte) ;

    serialPort1.DrainWriteBuffer() ;
    serialPort2.DrainWriteBuffer() ;
    
    // Allow time for the read buffers to show that data is available.
    usleep(readBufferDelay) ;

    ASSERT_TRUE(serialPort1.IsDataAvailable()) ;
    ASSERT_TRUE(serialPort2.IsDataAvailable()) ;

    serialPort1.FlushIOBuffers() ;
    serialPort2.FlushIOBuffers() ;

    ASSERT_FALSE(serialPort1.IsDataAvailable()) ;
    ASSERT_FALSE(serialPort2.IsDataAvailable()) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortIsDataAvailableTest()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    ASSERT_FALSE(serialPort1.IsDataAvailable()) ;
    ASSERT_FALSE(serialPort2.IsDataAvailable()) ;

    char writeByte = 'a';
    char readByte = 'b';

    serialPort1.WriteByte(writeByte) ;
    serialPort1.DrainWriteBuffer() ;

    // Allow time for the read buffer to show that data is available.
    usleep(readBufferDelay) ;

    ASSERT_TRUE(serialPort2.IsDataAvailable()) ;

    serialPort2.ReadByte(readByte, 1) ;
    ASSERT_EQ(readByte, writeByte) ;

    serialPort2.WriteByte(writeByte) ;
    serialPort2.DrainWriteBuffer() ;

    // Allow time for the read buffer to show that data is available.
    usleep(readBufferDelay) ;

    ASSERT_TRUE(serialPort1.IsDataAvailable()) ;

    serialPort1.ReadByte(readByte, 1) ;
    ASSERT_EQ(readByte, writeByte) ;

    ASSERT_FALSE(serialPort1.IsDataAvailable()) ;
    ASSERT_FALSE(serialPort2.IsDataAvailable()) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortIsOpenTest()
{
    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;

    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortSetGetBaudRate()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    for(const auto baud_rate: baudRates)
    {
        serialPort1.SetBaudRate(baud_rate) ;
        serialPort2.SetBaudRate(baud_rate) ;

        const auto baudRate1 = serialPort1.GetBaudRate() ;
        const auto baudRate2 = serialPort1.GetBaudRate() ;

        ASSERT_EQ(baudRate1, baud_rate) ;
        ASSERT_EQ(baudRate2, baud_rate) ;
    }

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortSetGetCharacterSize()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    for(const auto char_size: characterSizes)
    {
        // @NOTE - Smaller CharSize values appear to be invalid on x86 Linux.
        if (char_size < CharacterSize::CHAR_SIZE_7)
        {
            continue;
        }

        serialPort1.SetCharacterSize(char_size) ;
        serialPort2.SetCharacterSize(char_size) ;

        const auto characterSize1 = serialPort1.GetCharacterSize() ;
        const auto characterSize2 = serialPort2.GetCharacterSize() ;

        ASSERT_EQ(characterSize1, char_size) ;
        ASSERT_EQ(characterSize2, char_size) ;
    }

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortSetGetFlowControl()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    for (const auto flow_control: flowControlTypes)
    {
        // @NOTE - FLOW_CONTROL_SOFT flow control appears to be invalid on x86 Linux.
        if (flow_control == FlowControl::FLOW_CONTROL_SOFTWARE)
        {
            continue;
        }

        serialPort1.SetFlowControl(flow_control) ;
        serialPort2.SetFlowControl(flow_control) ;

        const auto flowControl1 = serialPort1.GetFlowControl() ;
        const auto flowControl2 = serialPort2.GetFlowControl() ;

        ASSERT_EQ(flowControl1, flow_control) ;
        ASSERT_EQ(flowControl2, flow_control) ;
    }

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortSetGetParity()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    for (const auto parity: parityTypes)
    {
        serialPort1.SetParity(parity) ;
        serialPort2.SetParity(parity) ;

        const auto parity1 = serialPort1.GetParity() ;
        const auto parity2 = serialPort2.GetParity() ;

        ASSERT_EQ(parity1, parity) ;
        ASSERT_EQ(parity2, parity) ;
    }

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortSetGetStopBits()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    for (const auto stop_bits: stopBits)
    {
        serialPort1.SetStopBits(stop_bits) ;
        serialPort2.SetStopBits(stop_bits) ;

        const auto stopBits1 = serialPort1.GetStopBits() ;
        const auto stopBits2 = serialPort2.GetStopBits() ;

        ASSERT_EQ(stopBits1, stop_bits) ;
        ASSERT_EQ(stopBits2, stop_bits) ;
    }

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortSetGetVMin()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    ASSERT_TRUE(serialPort1.IsOpen()) ;

    for (short i = 0; i < 5; i++)
    {
        serialPort1.SetVMin(i) ;
        short vMin = serialPort1.GetVMin() ;
        ASSERT_EQ(vMin, i) ;
    }

    serialPort1.Close() ;
    ASSERT_FALSE(serialPort1.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortSetGetVTime()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    ASSERT_TRUE(serialPort1.IsOpen()) ;

    for (short i = 0; i < 5; i++)
    {
        serialPort1.SetVTime(i) ;
        short vTime = serialPort1.GetVTime() ;
        ASSERT_EQ(vTime, i) ;
    }

    serialPort1.Close() ;
    ASSERT_FALSE(serialPort1.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortSetGetDTR()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    serialPort1.SetFlowControl(FlowControl::FLOW_CONTROL_HARDWARE) ;
    serialPort2.SetFlowControl(FlowControl::FLOW_CONTROL_HARDWARE) ;

    bool dtrLine1 = false;
    bool dtrLine2 = false;

    dtrLine1 = serialPort1.GetDTR() ;
    dtrLine2 = serialPort2.GetDTR() ;

    ASSERT_TRUE(dtrLine1) ;
    ASSERT_TRUE(dtrLine2) ;

    serialPort1.SetDTR(false) ;
    serialPort2.SetDTR(false) ;

    dtrLine1 = serialPort1.GetDTR() ;
    dtrLine2 = serialPort2.GetDTR() ;

    ASSERT_FALSE(dtrLine1) ;
    ASSERT_FALSE(dtrLine2) ;

    serialPort1.SetDTR(true) ;
    serialPort2.SetDTR(true) ;

    dtrLine1 = serialPort1.GetDTR() ;
    dtrLine2 = serialPort2.GetDTR() ;

    ASSERT_TRUE(dtrLine1) ;
    ASSERT_TRUE(dtrLine2) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortSetGetRTS()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    serialPort1.SetFlowControl(FlowControl::FLOW_CONTROL_HARDWARE) ;
    serialPort2.SetFlowControl(FlowControl::FLOW_CONTROL_HARDWARE) ;

    bool rtsLine1 = false;
    bool rtsLine2 = false;

    rtsLine1 = serialPort1.GetRTS() ;
    rtsLine2 = serialPort2.GetRTS() ;
    
    ASSERT_TRUE(rtsLine1) ;
    ASSERT_TRUE(rtsLine2) ;

    serialPort1.SetRTS(false) ;
    serialPort2.SetRTS(false) ;
    
    rtsLine1 = serialPort1.GetRTS() ;
    rtsLine2 = serialPort2.GetRTS() ;
    
    ASSERT_FALSE(rtsLine1) ;
    ASSERT_FALSE(rtsLine2) ;

    serialPort1.SetRTS(true) ;
    serialPort2.SetRTS(true) ;

    rtsLine1 = serialPort1.GetRTS() ;
    rtsLine2 = serialPort2.GetRTS() ;

    ASSERT_TRUE(rtsLine1) ;
    ASSERT_TRUE(rtsLine2) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortSetRTSGetCTS()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    serialPort1.SetFlowControl(FlowControl::FLOW_CONTROL_HARDWARE) ;
    serialPort2.SetFlowControl(FlowControl::FLOW_CONTROL_HARDWARE) ;

    bool ctsLine1 = false;
    bool ctsLine2 = false;

    ctsLine1 = serialPort1.GetCTS() ;
    ctsLine2 = serialPort2.GetCTS() ;

    ASSERT_TRUE(ctsLine1) ;
    ASSERT_TRUE(ctsLine2) ;

    serialPort1.SetRTS(false) ;
    serialPort2.SetRTS(false) ;

    ctsLine1 = serialPort1.GetCTS() ;
    ctsLine2 = serialPort2.GetCTS() ;

    ASSERT_FALSE(ctsLine1) ;
    ASSERT_FALSE(ctsLine2) ;

    serialPort1.SetRTS(true) ;
    serialPort2.SetRTS(true) ;

    ctsLine1 = serialPort1.GetCTS() ;
    ctsLine2 = serialPort2.GetCTS() ;

    ASSERT_TRUE(ctsLine1) ;
    ASSERT_TRUE(ctsLine2) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortSetDTRGetDSR()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    serialPort1.SetFlowControl(FlowControl::FLOW_CONTROL_HARDWARE) ;
    serialPort2.SetFlowControl(FlowControl::FLOW_CONTROL_HARDWARE) ;

    bool dsrStatus1 = false;
    bool dsrStatus2 = false;

    dsrStatus1 = serialPort1.GetDSR() ;
    dsrStatus2 = serialPort1.GetDSR() ;

    ASSERT_TRUE(dsrStatus1) ;
    ASSERT_TRUE(dsrStatus2) ;

    serialPort1.SetDTR(false) ;
    serialPort2.SetDTR(false) ;

    dsrStatus1 = serialPort1.GetDSR() ;
    dsrStatus2 = serialPort2.GetDSR() ;

    ASSERT_FALSE(dsrStatus1) ;
    ASSERT_FALSE(dsrStatus2) ;

    serialPort1.SetDTR(true) ;
    serialPort2.SetDTR(true) ;

    dsrStatus1 = serialPort1.GetDSR() ;
    dsrStatus2 = serialPort2.GetDSR() ;

    ASSERT_TRUE(dsrStatus1) ;
    ASSERT_TRUE(dsrStatus2) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortGetFileDescriptor()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    int fileDescriptor1 = serialPort1.GetFileDescriptor() ;
    int fileDescriptor2 = serialPort2.GetFileDescriptor() ;

    ASSERT_GT(fileDescriptor1, 0) ;
    ASSERT_GT(fileDescriptor2, 0) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortGetNumberOfBytesAvailable()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    char writeByte1 = 'a';
    char writeByte2 = 'A';

    char readByte1  = 'b';
    char readByte2  = 'B';

    int bytesAvailable1 = 0;
    int bytesAvailable2 = 0;

    bytesAvailable1 = serialPort1.GetNumberOfBytesAvailable() ;
    bytesAvailable2 = serialPort2.GetNumberOfBytesAvailable() ;

    serialPort1.WriteByte(writeByte1) ;
    serialPort2.WriteByte(writeByte2) ;

    serialPort1.DrainWriteBuffer() ;
    serialPort2.DrainWriteBuffer() ;

    usleep(readBufferDelay) ;

    bytesAvailable1 = serialPort1.GetNumberOfBytesAvailable() ;
    bytesAvailable2 = serialPort2.GetNumberOfBytesAvailable() ;

    ASSERT_EQ(bytesAvailable1, 1) ;
    ASSERT_EQ(bytesAvailable2, 1) ;

    serialPort1.ReadByte(readByte2, 1) ;
    serialPort2.ReadByte(readByte1, 1) ;

    bytesAvailable1 = serialPort1.GetNumberOfBytesAvailable() ;
    bytesAvailable2 = serialPort2.GetNumberOfBytesAvailable() ;

    ASSERT_EQ(bytesAvailable1, 0) ;
    ASSERT_EQ(bytesAvailable2, 0) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

#ifdef __linux__
void
SerialPortUnitTests::testSerialPortGetAvailableSerialPorts()
{
    // Scan while the test ports are closed. Ports are opened with exclusive
    // access by default, so an open port cannot be probed and is not listed.
    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;

    const auto ports1 = serialPort1.GetAvailableSerialPorts() ;
    const auto ports2 = serialPort2.GetAvailableSerialPorts() ;

    // Both objects see the same ports, and the two test ports are among them.
    ASSERT_EQ(ports1, ports2) ;
    EXPECT_NE(std::find(ports1.begin(), ports1.end(), SERIAL_PORT_1), ports1.end())
        << SERIAL_PORT_1 << " is not listed" ;
    EXPECT_NE(std::find(ports1.begin(), ports1.end(), SERIAL_PORT_2), ports1.end())
        << SERIAL_PORT_2 << " is not listed" ;
}
#endif

void
SerialPortUnitTests::testSerialPortReadDataBufferWriteDataBuffer()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    constexpr size_t data_count = 75;

    DataBuffer writeVector1;
    DataBuffer writeVector2;

    // Test using ASCII characters.
    for (unsigned char i = 0; i < data_count; i++)
    {
        writeVector1.push_back((48 + i)) ;
        writeVector2.push_back((122 - i)) ;
    }

    serialPort1.Write(writeVector1) ;
    serialPort2.Write(writeVector2) ;

    serialPort1.DrainWriteBuffer() ;
    serialPort2.DrainWriteBuffer() ;

    DataBuffer readVector1;
    DataBuffer readVector2;

    serialPort1.Read(readVector2, data_count, timeOutMilliseconds) ;
    serialPort2.Read(readVector1, data_count, timeOutMilliseconds) ;

    ASSERT_EQ(readVector1, writeVector1) ;
    ASSERT_EQ(readVector2, writeVector2) ;

    readVector1.clear() ;
    readVector2.clear() ;

    //
    // Read data on serialPort2 for a certain period of time by setting the
    // second argument of SerialPort::Read() to 0. Make sure that the
    // time duration is correct.
    //
    using namespace std::literals::chrono_literals ;
    constexpr auto TEST_READ_DURATION = 75ms ;
    const auto start_time = std::chrono::high_resolution_clock::now() ;
    bool timeOutTestPass = false;
    try
    {
        serialPort1.Write(writeVector1) ;
        serialPort1.DrainWriteBuffer() ;
        serialPort2.Read(readVector1, 0, TEST_READ_DURATION.count()) ;
    }
    catch(const ReadTimeout&)
    {
        //
        // Make sure that the timeout period was close to what we specified
        // within a small margin.
        //
        constexpr auto TIMEOUT_DURATION_MARGIN = 30ms ;
        const auto elapsed_time =(
            std::chrono::high_resolution_clock::now() - start_time) ;
        if (elapsed_time - TEST_READ_DURATION < TIMEOUT_DURATION_MARGIN) {
            timeOutTestPass = true;
        }
    }

    ASSERT_TRUE(timeOutTestPass) ;
    ASSERT_EQ(readVector1, writeVector1) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortReadStringWriteString()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    bool timeOutTestPass = false;

    serialPort1.Write(writeString1) ;
    serialPort2.Write(writeString2) ;

    serialPort1.DrainWriteBuffer() ;
    serialPort2.DrainWriteBuffer() ;

    serialPort1.Read(readString2, writeString2.size(), timeOutMilliseconds) ;
    serialPort2.Read(readString1, writeString1.size(), timeOutMilliseconds) ;

    ASSERT_EQ(readString1, writeString1) ;
    ASSERT_EQ(readString2, writeString2) ;

    timeOutTestPass = false;

    readString1.clear() ;
    readString2.clear() ;

    try
    {
        serialPort1.Write(writeString1) ;

        serialPort1.DrainWriteBuffer() ;

        serialPort2.Read(readString1, 0, 75) ;
    }
    catch (...)
    {
        timeOutTestPass = true;
    }

    ASSERT_TRUE(timeOutTestPass) ;
    ASSERT_EQ(readString1, writeString1) ;
    
    serialPort1.Close() ;
    serialPort2.Close() ;
    
    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortReadStringWriteCharArray()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    // A buffer with an embedded NUL byte, which cannot be written intact
    // through a null-terminated C string interface (see issue #177).
    const char embeddedNulCharArray[] = {'A', '\0', 'B'} ;
    const size_t embeddedNulCharArraySize = sizeof(embeddedNulCharArray) ;

    std::string readEmbeddedNulString ;

    serialPort1.Write(embeddedNulCharArray, embeddedNulCharArraySize) ;
    serialPort1.DrainWriteBuffer() ;

    serialPort2.Read(readEmbeddedNulString,
                     embeddedNulCharArraySize,
                     timeOutMilliseconds) ;

    const std::string expectedEmbeddedNulString(embeddedNulCharArray,
                                                embeddedNulCharArraySize) ;

    ASSERT_EQ(readEmbeddedNulString.size(), embeddedNulCharArraySize) ;
    ASSERT_EQ(readEmbeddedNulString, expectedEmbeddedNulString) ;

    // Writing in the other direction with a longer buffer, using only
    // part of it, verifies the explicit size is honored.
    const char partialCharArray[] = {'x', 'y', '\0', 'z', 'w', 'v'} ;
    const size_t partialCharArrayWriteSize = 4 ;

    std::string readPartialString ;

    serialPort2.Write(partialCharArray, partialCharArrayWriteSize) ;
    serialPort2.DrainWriteBuffer() ;

    serialPort1.Read(readPartialString,
                     partialCharArrayWriteSize,
                     timeOutMilliseconds) ;

    const std::string expectedPartialString(partialCharArray,
                                            partialCharArrayWriteSize) ;

    ASSERT_EQ(readPartialString, expectedPartialString) ;

    // No bytes beyond the requested size should have been sent.
    bool timeOutTestPass = false ;
    unsigned char unexpectedByte = 0 ;

    try
    {
        serialPort1.ReadByte(unexpectedByte, 1) ;
    }
    catch (const ReadTimeout&)
    {
        timeOutTestPass = true ;
    }

    ASSERT_TRUE(timeOutTestPass) ;

    // A zero-length write is a no-op, even with a null pointer.
    ASSERT_NO_THROW(serialPort1.Write(nullptr, 0)) ;

    // A null pointer with a nonzero size is rejected.
    ASSERT_THROW(serialPort1.Write(nullptr, 1), std::invalid_argument) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;

    // Writing to a closed port throws.
    ASSERT_THROW(serialPort1.Write(embeddedNulCharArray, embeddedNulCharArraySize),
                 NotOpen) ;
}

void
SerialPortUnitTests::testSerialPortReadCharArrayWriteCharArray()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    // Every byte value, including NUL and high-bit bytes, arrives intact
    // in a caller-supplied buffer (see issue #177).
    constexpr size_t allBytesSize = 256 ;
    char allBytesWritten[allBytesSize] ;
    char allBytesRead[allBytesSize] ;

    for (size_t i = 0; i < allBytesSize; i++)
    {
        allBytesWritten[i] = static_cast<char>(i) ;
        allBytesRead[i] = static_cast<char>(~i) ;
    }

    // Allow enough time for 256 bytes even at low baud rates.
    constexpr size_t allBytesTimeOutMilliseconds = 2000 ;

    serialPort1.Write(allBytesWritten, allBytesSize) ;
    serialPort1.DrainWriteBuffer() ;

    serialPort2.Read(allBytesRead, allBytesSize, allBytesTimeOutMilliseconds) ;

    ASSERT_EQ(std::string(allBytesRead, allBytesSize),
              std::string(allBytesWritten, allBytesSize)) ;

    // Only numberOfBytes bytes are written into the buffer; the bytes after
    // it are left untouched, and the unread data stays at the port.
    const char sentCharArray[] = {'a', '\0', 'b', 'c', 'd', 'e'} ;
    const size_t sentSize = sizeof(sentCharArray) ;
    const size_t firstReadSize = 4 ;
    const char canary = '#' ;

    char receivedCharArray[sentSize] ;
    std::fill(receivedCharArray, receivedCharArray + sentSize, canary) ;

    serialPort2.Write(sentCharArray, sentSize) ;
    serialPort2.DrainWriteBuffer() ;

    serialPort1.Read(receivedCharArray, firstReadSize, timeOutMilliseconds) ;

    ASSERT_EQ(std::string(receivedCharArray, firstReadSize),
              std::string(sentCharArray, firstReadSize)) ;
    ASSERT_EQ(receivedCharArray[firstReadSize], canary) ;
    ASSERT_EQ(receivedCharArray[firstReadSize + 1], canary) ;

    serialPort1.Read(receivedCharArray + firstReadSize,
                     sentSize - firstReadSize,
                     timeOutMilliseconds) ;

    ASSERT_EQ(std::string(receivedCharArray, sentSize),
              std::string(sentCharArray, sentSize)) ;

    // When fewer bytes arrive than requested, ReadTimeout is thrown and the
    // bytes that did arrive are at the start of the buffer.
    const char shortCharArray[] = {'x', '\0', 'z'} ;
    const size_t shortSize = sizeof(shortCharArray) ;
    char shortReadCharArray[shortSize + 2] ;

    serialPort1.Write(shortCharArray, shortSize) ;
    serialPort1.DrainWriteBuffer() ;

    ASSERT_THROW(serialPort2.Read(shortReadCharArray,
                                  sizeof(shortReadCharArray),
                                  timeOutMilliseconds),
                 ReadTimeout) ;

    ASSERT_EQ(std::string(shortReadCharArray, shortSize),
              std::string(shortCharArray, shortSize)) ;

    // A zero-length read returns at once, even with a null pointer and no
    // data waiting.
    char unusedChar = canary ;
    ASSERT_NO_THROW(serialPort1.Read(&unusedChar, 0, timeOutMilliseconds)) ;
    ASSERT_EQ(unusedChar, canary) ;
    ASSERT_NO_THROW(serialPort1.Read(nullptr, 0)) ;

    // A null pointer with a nonzero size is rejected.
    ASSERT_THROW(serialPort1.Read(nullptr, 1, timeOutMilliseconds),
                 std::invalid_argument) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;

    // Reading from a closed port throws.
    ASSERT_THROW(serialPort1.Read(allBytesRead, allBytesSize, timeOutMilliseconds),
                 NotOpen) ;
}

void
SerialPortUnitTests::testSerialPortReadByteWriteByte()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    bool timeOutTestPass = false;

    char writeByte1 = 'a';
    unsigned char writeByte2 = 'A';

    char readByte1  = 'b';
    unsigned char readByte2  = 'B';

    serialPort1.WriteByte(writeByte1) ;
    serialPort2.WriteByte(writeByte2) ;

    serialPort1.DrainWriteBuffer() ;
    serialPort2.DrainWriteBuffer() ;

    serialPort1.ReadByte(readByte2, timeOutMilliseconds) ;
    serialPort2.ReadByte(readByte1, timeOutMilliseconds) ;

    ASSERT_EQ(readByte1, writeByte1) ;
    ASSERT_EQ(readByte2, writeByte2) ;

    try
    {
        serialPort1.ReadByte(readByte1, 1) ;
        serialPort2.ReadByte(readByte2, 1) ;
    }
    catch (...)
    {
        timeOutTestPass = true;
    }

    ASSERT_TRUE(timeOutTestPass) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

void
SerialPortUnitTests::testSerialPortReadLineWriteString()
{
    serialPort1.Open(SERIAL_PORT_1) ;
    serialPort2.Open(SERIAL_PORT_2) ;

    ASSERT_TRUE(serialPort1.IsOpen()) ;
    ASSERT_TRUE(serialPort2.IsOpen()) ;

    bool timeOutTestPass = false;

    serialPort1.Write(writeString1 + '\n') ;
    serialPort2.Write(writeString2 + '\n') ;

    serialPort1.DrainWriteBuffer() ;
    serialPort2.DrainWriteBuffer() ;

    serialPort1.ReadLine(readString2, '\n', timeOutMilliseconds) ;
    serialPort2.ReadLine(readString1, '\n', timeOutMilliseconds) ;

    ASSERT_EQ(readString1, writeString1 + '\n') ;
    ASSERT_EQ(readString2, writeString2 + '\n') ;

    try
    {
        serialPort1.ReadLine(readString2, '\n', 1) ;
        serialPort2.ReadLine(readString1, '\n', 1) ;
    }
    catch (...)
    {
        timeOutTestPass = true;
    }

    ASSERT_TRUE(timeOutTestPass) ;

    serialPort1.Close() ;
    serialPort2.Close() ;

    ASSERT_FALSE(serialPort1.IsOpen()) ;
    ASSERT_FALSE(serialPort2.IsOpen()) ;
}

TEST_F(SerialPortUnitTests, testSerialPortConstructors)
{
    SCOPED_TRACE("Serial Port Constructors Tests") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortConstructors() ;
    }  
}

TEST_F(SerialPortUnitTests, testSerialPortMoveConstruction)
{
    SCOPED_TRACE("Serial Port Move Constructor Tests") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortMoveConstruction() ;
    }  
}

TEST_F(SerialPortUnitTests, testSerialPortMoveAssignment)
{
    SCOPED_TRACE("Serial Port Move Assignment Tests") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortMoveAssignment() ;
    }  
}

TEST_F(SerialPortUnitTests, testSerialPortOpenClose)
{
    SCOPED_TRACE("Serial Port Open() and Close() Test") ;

    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortOpenClose() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortDrainWriteBuffer)
{
    SCOPED_TRACE("Serial Port DrainWriteBuffer() Test") ;

    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortDrainWriteBuffer() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortFlushInputBuffer)
{
    SCOPED_TRACE("Serial Port FlushInputBuffer() Test") ;

    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortFlushInputBuffer() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortFlushOutputBuffer)
{
    SCOPED_TRACE("Serial Port FlushOutputBuffer() Test") ;

    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortFlushOutputBuffer() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortFlushIOBuffers)
{
    SCOPED_TRACE("Serial Port FlushIOBuffers() Test") ;

    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortFlushIOBuffers() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortIsDataAvailableTest)
{
    SCOPED_TRACE("Serial Port IsDataAvailable() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortIsDataAvailableTest() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortIsOpenTest)
{
    SCOPED_TRACE("Serial Port IsOpen() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortIsOpenTest() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortSetGetBaudRate)
{
    SCOPED_TRACE("Serial Port SetBaudRate() and GetBaudRate() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortSetGetBaudRate() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortSetGetCharacterSize)
{
    SCOPED_TRACE("Serial Port SetCharacterSize() and GetCharacterSize() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortSetGetCharacterSize() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortSetGetParity)
{
    SCOPED_TRACE("Serial Port SetParityType() and GetParityType() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortSetGetParity() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortSetGetFlowControl)
{
    SCOPED_TRACE("Serial Port SetFlowControl() and GetFlowControl() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortSetGetFlowControl() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortSetGetStopBits)
{
    SCOPED_TRACE("Serial Port SetStopBits() and GetStopBits() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortSetGetStopBits() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortSetGetVMin)
{
    SCOPED_TRACE("Serial Port SetVMin() and GetVMin() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortSetGetVMin() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortSetGetVTime)
{
    SCOPED_TRACE("Serial Port SetVTime() and GetVTime() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortSetGetVTime() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortSetGetDTR)
{
    SCOPED_TRACE("Serial Port SetDTR() and GetDTR() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortSetGetDTR() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortSetGetRTS)
{
    SCOPED_TRACE("Serial Port SetRTS() and GetRTS() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortSetGetRTS() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortSetRTSGetCTS)
{
    SCOPED_TRACE("Serial Port SetRTS() and GetCTS() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortSetRTSGetCTS() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortSetDTRGetDSR)
{
    SCOPED_TRACE("Serial Port SetDTR() and GetDSR() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortSetDTRGetDSR() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortGetFileDescriptor)
{
    SCOPED_TRACE("Serial Port GetFileDescriptor() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortGetFileDescriptor() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortGetNumberOfBytesAvailable)
{
    SCOPED_TRACE("Serial Port GetNumberOfBytesAvailable() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortGetNumberOfBytesAvailable() ;
    }
}

#ifdef __linux__
TEST_F(SerialPortUnitTests, testSerialPortGetAvailableSerialPorts)
{
    SCOPED_TRACE("Serial Port GetAvailableSerialPorts() Test") ;
    
    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortGetAvailableSerialPorts() ;
    }
}
#endif

TEST_F(SerialPortUnitTests, testSerialPortReadDataBufferWriteDataBuffer)
{
    SCOPED_TRACE("Serial Port Read(DataBuffer) and Write(DataBuffer) Test") ;

    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortReadDataBufferWriteDataBuffer() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortReadStringWriteString)
{
    SCOPED_TRACE("Serial Port Read(string) and Write(string) Test") ;

    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortReadStringWriteString() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortReadStringWriteCharArray)
{
    SCOPED_TRACE("Serial Port Read(string) and Write(const char*, size_t) Test") ;

    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortReadStringWriteCharArray() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortReadCharArrayWriteCharArray)
{
    SCOPED_TRACE("Serial Port Read(char*, size_t) and Write(const char*, size_t) Test") ;

    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortReadCharArrayWriteCharArray() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortReadByteWriteByte)
{
    SCOPED_TRACE("Serial Port ReadByte() and WriteByte() Test") ;

    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortReadByteWriteByte() ;
    }
}

TEST_F(SerialPortUnitTests, testSerialPortReadLineWriteString)
{
    SCOPED_TRACE("Serial Port ReadLine() and Write(string) Test") ;

    for (size_t i = 0; i < TEST_ITERATIONS; i++)
    {
        testSerialPortReadLineWriteString() ;
    }
}

/**
 * @brief Hardware-independent ReadLine tests using a pseudoterminal.
 */
class SerialPortReadLineTests : public ::testing::Test
{
protected:
    /**
     * @brief Opens the serial port on a pseudoterminal slave.
     */
    void SetUp() override
    {
        mMaster = posix_openpt(O_RDWR | O_NOCTTY) ;
        ASSERT_GE(mMaster, 0) ;
        ASSERT_EQ(grantpt(mMaster), 0) ;
        ASSERT_EQ(unlockpt(mMaster), 0) ;

        const auto slave_name = ptsname(mMaster) ;
        ASSERT_NE(slave_name, nullptr) ;
        ASSERT_NO_THROW(mPort.Open(slave_name)) ;
    }

    /**
     * @brief Closes both ends of the pseudoterminal.
     */
    void TearDown() override
    {
        if (mPort.IsOpen())
        {
            EXPECT_NO_THROW(mPort.Close()) ;
        }
        if (mMaster >= 0)
        {
            EXPECT_EQ(close(mMaster), 0) ;
        }
    }

    /** @brief Pseudoterminal master used to supply input. */
    int mMaster = -1 ;

    /** @brief Serial port under test. */
    SerialPort mPort {} ;
} ;

/**
 * @brief Hardware-independent blocking status tests using a pseudoterminal.
 */
class SerialPortBlockingStatusTests : public SerialPortReadLineTests
{
protected:
    /**
     * @brief Returns true if the port's descriptor is in blocking mode,
     *        read directly from the descriptor's file status flags.
     */
    bool IsDescriptorBlocking()
    {
        const int flags = fcntl(mPort.GetFileDescriptor(), F_GETFL) ; // NOLINT (hicpp-vararg)
        EXPECT_NE(flags, -1) ;
        return (flags & O_NONBLOCK) == 0 ; // NOLINT (hicpp-signed-bitwise)
    }
} ;

TEST_F(SerialPortBlockingStatusTests, testGetMatchesDescriptorFlags)
{
    // Ports are opened non-blocking.
    EXPECT_FALSE(IsDescriptorBlocking()) ;
    EXPECT_FALSE(mPort.GetSerialPortBlockingStatus()) ;

    mPort.SetSerialPortBlockingStatus(true) ;
    EXPECT_TRUE(IsDescriptorBlocking()) ;
    EXPECT_TRUE(mPort.GetSerialPortBlockingStatus()) ;

    mPort.SetSerialPortBlockingStatus(false) ;
    EXPECT_FALSE(IsDescriptorBlocking()) ;
    EXPECT_FALSE(mPort.GetSerialPortBlockingStatus()) ;
}

TEST_F(SerialPortBlockingStatusTests, testClosedPortThrows)
{
    mPort.Close() ;
    EXPECT_THROW(mPort.GetSerialPortBlockingStatus(), NotOpen) ;
    EXPECT_THROW(mPort.SetSerialPortBlockingStatus(true), NotOpen) ;
}

TEST_F(SerialPortReadLineTests, testAllByteTerminators)
{
    for (unsigned int value = 0; value <= 255; ++value)
    {
        SCOPED_TRACE(value) ;
        const auto terminator = static_cast<char>(value) ;
        const std::string expected = std::string(3, static_cast<char>(value + 1)) + terminator ;
        const std::string input = expected + "next\n" ;
        ASSERT_EQ(write(mMaster, input.data(), input.size()), static_cast<ssize_t>(input.size())) ;

        std::string actual = "old contents" ;
        ASSERT_NO_THROW(mPort.ReadLine(actual, terminator, 100)) ;
        ASSERT_EQ(actual, expected) ;

        // The following record must remain available, including its terminator.
        ASSERT_NO_THROW(mPort.ReadLine(actual, '\n', 100)) ;
        ASSERT_EQ(actual, "next\n") ;
    }
}

TEST_F(SerialPortReadLineTests, testEmptyRecords)
{
    for (const auto terminator : {'\0', '\n', static_cast<char>(0xff)})
    {
        ASSERT_EQ(write(mMaster, &terminator, 1), 1) ;
        std::string actual = "old contents" ;
        ASSERT_NO_THROW(mPort.ReadLine(actual, terminator, 100)) ;
        ASSERT_EQ(actual, std::string(1, terminator)) ;
    }
}

TEST_F(SerialPortReadLineTests, testNullTerminatorWithoutTimeout)
{
    const std::string expected("abc\0", 4) ;
    ASSERT_EQ(write(mMaster, expected.data(), expected.size()), static_cast<ssize_t>(expected.size())) ;
    std::string actual ;
    ASSERT_NO_THROW(mPort.ReadLine(actual, '\0')) ;
    EXPECT_EQ(actual, expected) ;
}

TEST_F(SerialPortReadLineTests, testMissingTerminatorTimesOut)
{
    for (const auto terminator : {'\0', '\n'})
    {
        std::string actual = "old contents" ;
        ASSERT_THROW(mPort.ReadLine(actual, terminator, 20), ReadTimeout) ;
        EXPECT_TRUE(actual.empty()) ;

        const std::string input = "partial" ;
        ASSERT_EQ(write(mMaster, input.data(), input.size()), static_cast<ssize_t>(input.size())) ;
        ASSERT_THROW(mPort.ReadLine(actual, terminator, 20), ReadTimeout) ;
        EXPECT_EQ(actual, input) ;
    }
}

TEST_F(SerialPortReadLineTests, testReadErrorIsNotReportedAsTimeout)
{
    mPort.Close() ;
    mPort.Open(ptsname(mMaster), std::ios_base::out) ;
    std::string actual = "old contents" ;
    try
    {
        mPort.ReadLine(actual, '\0', 100) ;
        FAIL() << "Expected a read error on a write-only port" ;
    }
    catch (const ReadTimeout&)
    {
        FAIL() << "A read error must not be reported as a timeout" ;
    }
    catch (const std::runtime_error&)
    {
        EXPECT_TRUE(actual.empty()) ;
    }
}

TEST_F(SerialPortReadLineTests, testClosedPortPreservesOutput)
{
    mPort.Close() ;
    std::string actual = "old contents" ;
    EXPECT_THROW(mPort.ReadLine(actual, '\0', 100), NotOpen) ;
    EXPECT_EQ(actual, "old contents") ;
}

/**
 * @brief Hardware-independent Read(char* const, size_t, size_t) timeout
 *        tests using a pseudoterminal.
 */
class SerialPortReadCharArrayTests : public SerialPortReadLineTests
{
} ;

TEST_F(SerialPortReadCharArrayTests, testBlockingModeHonorsTimeout)
{
    // In blocking mode a bare read() waits for data, so the timeout must not
    // depend on read() returning.
    mPort.SetSerialPortBlockingStatus(true) ;

    char buffer[1] = {} ;
    auto result = std::async(std::launch::async, [this, &buffer]() -> std::string
    {
        try
        {
            mPort.Read(buffer, sizeof(buffer), 50) ;
            return "no exception" ;
        }
        catch (const ReadTimeout&)
        {
            return "ReadTimeout" ;
        }
        catch (const std::exception& e)
        {
            return e.what() ;
        }
    }) ;

    if (result.wait_for(std::chrono::seconds(2)) != std::future_status::ready)
    {
        // Unblock the read so the test can finish, then report the failure.
        ASSERT_EQ(write(mMaster, "x", 1), 1) ;
        result.wait() ;
        FAIL() << "Read() blocked far past its 50 ms timeout in blocking mode" ;
    }

    EXPECT_EQ(result.get(), "ReadTimeout") ;
}

TEST_F(SerialPortReadCharArrayTests, testLateArrivalTimesOut)
{
    // At 50 baud one byte takes 160 ms, so waiting a whole byte time between
    // read attempts would overshoot a 10 ms timeout and accept a byte that
    // arrives at 50 ms.
    mPort.SetBaudRate(BaudRate::BAUD_50) ;

    std::thread writer([this]()
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(50)) ;
        EXPECT_EQ(write(mMaster, "x", 1), 1) ;
    }) ;

    char buffer[1] = {} ;
    const auto start = std::chrono::steady_clock::now() ;
    EXPECT_THROW(mPort.Read(buffer, sizeof(buffer), 10), ReadTimeout) ;
    const auto elapsed = std::chrono::steady_clock::now() - start ;
    writer.join() ;

    EXPECT_LT(elapsed, std::chrono::milliseconds(45)) ;
}

TEST_F(SerialPortReadCharArrayTests, testDelayedDataWithinTimeout)
{
    // Data that arrives in pieces before the deadline is read in full, in
    // both non-blocking and blocking mode.
    for (const bool blocking : {false, true})
    {
        SCOPED_TRACE(blocking ? "blocking" : "non-blocking") ;
        mPort.SetSerialPortBlockingStatus(blocking) ;

        std::thread writer([this]()
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20)) ;
            EXPECT_EQ(write(mMaster, "ab", 2), 2) ;
            std::this_thread::sleep_for(std::chrono::milliseconds(20)) ;
            EXPECT_EQ(write(mMaster, std::string("\0d", 2).data(), 2), 2) ;
        }) ;

        char buffer[4] = {} ;
        EXPECT_NO_THROW(mPort.Read(buffer, sizeof(buffer), 1000)) ;
        writer.join() ;

        EXPECT_EQ(std::string(buffer, sizeof(buffer)), std::string("ab\0d", 4)) ;
    }
}

TEST_F(SerialPortReadCharArrayTests, testReadErrorIsNotReportedAsTimeout)
{
    mPort.Close() ;
    mPort.Open(ptsname(mMaster), std::ios_base::out) ;

    char buffer[1] = {} ;
    try
    {
        mPort.Read(buffer, sizeof(buffer), 100) ;
        FAIL() << "Expected a read error on a write-only port" ;
    }
    catch (const ReadTimeout&)
    {
        FAIL() << "A read error must not be reported as a timeout" ;
    }
    catch (const std::runtime_error&)
    {
    }
}

TEST_F(SerialPortReadCharArrayTests, testBlockingModeNonDefaultVMinVTimeHonorsTimeout)
{
    // With VMIN=2 and VTIME=2 (200 ms) in blocking mode, a bare read() for
    // two bytes with only one queued waits for the VTIME inter-byte timer,
    // which must not stretch a 50 ms Read() timeout.
    mPort.SetSerialPortBlockingStatus(true) ;
    mPort.SetVMin(2) ;
    mPort.SetVTime(2) ;
    ASSERT_EQ(write(mMaster, "x", 1), 1) ;

    char buffer[2] = {} ;
    const auto start = std::chrono::steady_clock::now() ;
    EXPECT_THROW(mPort.Read(buffer, sizeof(buffer), 50), ReadTimeout) ;
    const auto elapsed = std::chrono::steady_clock::now() - start ;

    EXPECT_LT(elapsed, std::chrono::milliseconds(150)) ;
    EXPECT_EQ(buffer[0], 'x') ;

    // The caller's settings are left as they were.
    EXPECT_TRUE(mPort.GetSerialPortBlockingStatus()) ;
    EXPECT_EQ(mPort.GetVMin(), 2) ;
    EXPECT_EQ(mPort.GetVTime(), 2) ;
}

TEST_F(SerialPortReadCharArrayTests, testVMinLargerThanRequestDoesNotBlockRead)
{
    // A VMIN threshold larger than the number of bytes requested must not
    // stop Read() from returning the bytes it asked for, in either mode.
    for (const bool blocking : {true, false})
    {
        SCOPED_TRACE(blocking ? "blocking" : "non-blocking") ;
        mPort.SetSerialPortBlockingStatus(blocking) ;
        mPort.SetVMin(2) ;
        mPort.SetVTime(0) ;

        // One byte already queued.
        ASSERT_EQ(write(mMaster, "a", 1), 1) ;
        char buffer[1] = {} ;
        EXPECT_NO_THROW(mPort.Read(buffer, sizeof(buffer), 200)) ;
        EXPECT_EQ(buffer[0], 'a') ;

        // One byte arriving after Read() has started waiting.
        std::thread writer([this]()
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(30)) ;
            EXPECT_EQ(write(mMaster, "b", 1), 1) ;
        }) ;
        buffer[0] = 0 ;
        EXPECT_NO_THROW(mPort.Read(buffer, sizeof(buffer), 500)) ;
        writer.join() ;
        EXPECT_EQ(buffer[0], 'b') ;

        EXPECT_EQ(mPort.GetSerialPortBlockingStatus(), blocking) ;
        EXPECT_EQ(mPort.GetVMin(), 2) ;
    }
}
