// Mirrors src/libserial/SerialPortConstants.h. The scoped enums become
// Python enum classes at module level, for example
// libserial.BaudRate.BAUD_115200.

typedef std::vector<unsigned char> DataBuffer;

// SerialPortConstants.h defines BAUD_2000000 and above only when __MAX_BAUD >
// B2000000. The build systems disable this feature when that test fails.
%Feature BAUD_ABOVE_2000000

enum class BaudRate
{
    BAUD_50,
    BAUD_75,
    BAUD_110,
    BAUD_134,
    BAUD_150,
    BAUD_200,
    BAUD_300,
    BAUD_600,
    BAUD_1200,
    BAUD_1800,
    BAUD_2400,
    BAUD_4800,
    BAUD_9600,
    BAUD_19200,
    BAUD_38400,
    BAUD_57600,
    BAUD_115200,
    BAUD_230400,
%If (Linux)
    BAUD_460800,
    BAUD_500000,
    BAUD_576000,
    BAUD_921600,
    BAUD_1000000,
    BAUD_1152000,
    BAUD_1500000,
%If (BAUD_ABOVE_2000000)
    BAUD_2000000,
    BAUD_2500000,
    BAUD_3000000,
    BAUD_3500000,
    BAUD_4000000,
%End
%End
    BAUD_DEFAULT,
    BAUD_INVALID,
};

enum class CharacterSize
{
    CHAR_SIZE_5,
    CHAR_SIZE_6,
    CHAR_SIZE_7,
    CHAR_SIZE_8,
    CHAR_SIZE_DEFAULT,
    CHAR_SIZE_INVALID,
};

enum class FlowControl
{
    FLOW_CONTROL_HARDWARE,
    FLOW_CONTROL_SOFTWARE,
    FLOW_CONTROL_NONE,
    FLOW_CONTROL_DEFAULT,
    FLOW_CONTROL_INVALID,
};

enum class Parity
{
    PARITY_EVEN,
    PARITY_ODD,
    PARITY_NONE,
    PARITY_DEFAULT,
    PARITY_INVALID,
};

enum class StopBits
{
    STOP_BITS_1,
    STOP_BITS_2,
    STOP_BITS_DEFAULT,
    STOP_BITS_INVALID,
};

