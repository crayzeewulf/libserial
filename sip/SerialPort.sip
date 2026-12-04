// Mirrors SerialPort in src/libserial/SerialPort.h.
//
// C++ output parameters are return values in Python:
//
//   SerialPort.Read(numberOfBytes=0, msTimeout=0)        -> bytes
//   SerialPort.ReadString(numberOfBytes=0, msTimeout=0)  -> str
//   SerialPort.ReadByte(msTimeout=0)                     -> int
//   SerialPort.ReadLine(lineTerminator="\n", msTimeout=0) -> str
//
// Write() takes either bytes (written unchanged) or str (encoded as UTF-8),
// and WriteByte() takes an int in the range 0-255. Calls that can block
// release the GIL. If a read times out, ReadTimeout is raised and any data
// received before the timeout is discarded. A read with no timeout (msTimeout
// of 0) cannot be interrupted with Ctrl-C while it waits, so loop over short
// timed reads where that matters (see recv_test.py).

class SerialPort
{
%TypeHeaderCode
#include <libserial/SerialPort.h>
%End

public:
    SerialPort();

    SerialPort(const std::string&     fileName,
               const BaudRate&        baudRate        = BaudRate::BAUD_DEFAULT,
               const CharacterSize&   characterSize   = CharacterSize::CHAR_SIZE_DEFAULT,
               const FlowControl&     flowControlType = FlowControl::FLOW_CONTROL_DEFAULT,
               const Parity&          parityType      = Parity::PARITY_DEFAULT,
               const StopBits&        stopBits        = StopBits::STOP_BITS_DEFAULT) /ReleaseGIL/;

    SerialPort(const std::string&     fileName,
               const BaudRate&        baudRate,
               const CharacterSize&   characterSize,
               const FlowControl&     flowControlType,
               const Parity&          parityType,
               const StopBits&        stopBits,
               bool                   exclusive) /ReleaseGIL/;

    virtual ~SerialPort() /ReleaseGIL/;

    // Python has no equivalent of std::ios_base::openmode, so the port is
    // always opened for reading and writing, as with the C++ default.
    void Open(const std::string& fileName,
              bool               exclusive = true);
%MethodCode
        std::exception_ptr error;

        Py_BEGIN_ALLOW_THREADS
        try
        {
            sipCpp->Open(*fileName, std::ios_base::in | std::ios_base::out, exclusive);
        }
        catch (...)
        {
            error = std::current_exception();
        }
        Py_END_ALLOW_THREADS

        if (error)
        {
            // Raise the same Python exception as the generated wrappers do
            // (see exceptions.sip).
            void* state = nullptr;
            sipExceptionHandler handler;
            bool handled = false;

            while (!handled && (handler = sipNextExceptionHandler(&state)) != nullptr)
            {
                handled = handler(error);
            }

            if (!handled)
            {
                sipRaiseUnknownException();
            }

            sipIsErr = 1;
        }
%End

    void OpenFileDescriptor(int  fileDescriptor,
                            bool exclusive = true) /ReleaseGIL/;

    void Close() /ReleaseGIL/;

    void DrainWriteBuffer() /ReleaseGIL/;

    void FlushInputBuffer();

    void FlushOutputBuffer();

    void FlushIOBuffers();

    bool IsDataAvailable();

    bool IsOpen() const;

    void SetDefaultSerialPortParameters();

    void SetBaudRate(const BaudRate& baudRate);

    BaudRate GetBaudRate() const;

    void SetCharacterSize(const CharacterSize& characterSize);

    CharacterSize GetCharacterSize() const;

    void SetFlowControl(const FlowControl& flowControlType);

    FlowControl GetFlowControl() const;

    void SetParity(const Parity& parityType);

    Parity GetParity() const;

    void SetStopBits(const StopBits& stopBits);

    StopBits GetStopBits() const;

    void SetVMin(short vmin);

    short GetVMin() const;

    void SetVTime(short vtime);

    short GetVTime() const;

    void SetDTR(bool dtrState = true);

    bool GetDTR() const;

    void SetRTS(bool rtsState = true);

    bool GetRTS() const;

    bool GetCTS();

    bool GetDSR();

    int GetFileDescriptor() const;

    int GetNumberOfBytesAvailable();

%If (Linux)
    std::vector<std::string> GetAvailableSerialPorts() const /ReleaseGIL/;
%End

    void Read(DataBuffer& dataBuffer /Out/,
              size_t                 numberOfBytes = 0,
              size_t                 msTimeout = 0) /ReleaseGIL/;

    void Read(std::string& dataString /Out/,
              size_t       numberOfBytes = 0,
              size_t       msTimeout = 0) /ReleaseGIL, PyName=ReadString/;

    void ReadByte(unsigned char& charBuffer /Out, PyInt/,
                  size_t         msTimeout = 0) /ReleaseGIL/;

    void ReadLine(std::string& dataString /Out/,
                  char         lineTerminator /Encoding="ASCII", TypeHintValue="chr(10)"/ = 10, // '\n'
                  size_t       msTimeout = 0) /ReleaseGIL/;

    void Write(const DataBuffer& dataBuffer) /ReleaseGIL/;

    void Write(const std::string& dataString) /ReleaseGIL/;

    void WriteByte(unsigned char charbuffer /PyInt/) /ReleaseGIL/;

    void SetSerialPortBlockingStatus(bool blockingStatus);

    bool GetSerialPortBlockingStatus() const;

    // modemLine is one of the TIOCM_* constants, for example termios.TIOCM_DTR.
    void SetModemControlLine(int  modemLine,
                             bool lineState);

    bool GetModemControlLine(int modemLine);

private:
    SerialPort(const SerialPort& otherSerialPort);
};
