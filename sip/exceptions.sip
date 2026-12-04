// Python exceptions raised for the C++ exceptions thrown by LibSerial.
//
//   LibSerial::NotOpen        -> libserial.NotOpen        (RuntimeError)
//   LibSerial::AlreadyOpen    -> libserial.AlreadyOpen    (RuntimeError)
//   LibSerial::OpenFailed     -> libserial.OpenFailed     (OSError)
//   LibSerial::ReadTimeout    -> libserial.ReadTimeout    (TimeoutError)
//   std::invalid_argument     -> ValueError
//   std::bad_alloc            -> MemoryError
//   any other std::exception  -> RuntimeError

%Exception LibSerial::NotOpen(SIP_RuntimeError) /PyName=NotOpen/
{
%TypeHeaderCode
#include <libserial/SerialPortConstants.h>
%End
%RaiseCode
    SIP_BLOCK_THREADS
    PyErr_SetString(sipException_LibSerial_NotOpen, sipExceptionRef.what());
    SIP_UNBLOCK_THREADS
%End
};

%Exception LibSerial::AlreadyOpen(SIP_RuntimeError) /PyName=AlreadyOpen/
{
%TypeHeaderCode
#include <libserial/SerialPortConstants.h>
%End
%RaiseCode
    SIP_BLOCK_THREADS
    PyErr_SetString(sipException_LibSerial_AlreadyOpen, sipExceptionRef.what());
    SIP_UNBLOCK_THREADS
%End
};

%Exception LibSerial::OpenFailed(SIP_OSError) /PyName=OpenFailed/
{
%TypeHeaderCode
#include <libserial/SerialPortConstants.h>
%End
%RaiseCode
    SIP_BLOCK_THREADS
    PyErr_SetString(sipException_LibSerial_OpenFailed, sipExceptionRef.what());
    SIP_UNBLOCK_THREADS
%End
};

%Exception LibSerial::ReadTimeout(SIP_TimeoutError) /PyName=ReadTimeout/
{
%TypeHeaderCode
#include <libserial/SerialPortConstants.h>
%End
%RaiseCode
    SIP_BLOCK_THREADS
    PyErr_SetString(sipException_LibSerial_ReadTimeout, sipExceptionRef.what());
    SIP_UNBLOCK_THREADS
%End
};

// Any other C++ exception. The handlers above are tried first, in order.
%Exception std::exception /Default/
{
%TypeHeaderCode
#include <exception>
#include <new>
#include <stdexcept>
%End
%RaiseCode
    SIP_BLOCK_THREADS
    if (dynamic_cast<const std::invalid_argument*>(&sipExceptionRef) != nullptr)
    {
        PyErr_SetString(PyExc_ValueError, sipExceptionRef.what());
    }
    else if (dynamic_cast<const std::bad_alloc*>(&sipExceptionRef) != nullptr)
    {
        PyErr_NoMemory();
    }
    else
    {
        PyErr_SetString(PyExc_RuntimeError, sipExceptionRef.what());
    }
    SIP_UNBLOCK_THREADS
%End
};
