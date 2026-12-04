// Conversions between the C++ standard library types used by LibSerial and
// Python types.
//
//   std::string                 <-> str   (UTF-8, with "surrogateescape" so
//                                          that any byte sequence read from a
//                                          port round-trips unchanged)
//   LibSerial::DataBuffer       <-> bytes (any bytes-like object is accepted)
//   std::vector<std::string>     -> list[str]

%MappedType std::string /TypeHint="str"/
{
%TypeHeaderCode
#include <string>
%End

%ConvertToTypeCode
    if (sipIsErr == nullptr)
    {
        return PyUnicode_Check(sipPy);
    }

    PyObject* encoded = PyUnicode_AsEncodedString(sipPy, "utf-8", "surrogateescape");

    if (encoded == nullptr)
    {
        *sipIsErr = 1;
        return 0;
    }

    *sipCppPtr = new std::string(PyBytes_AsString(encoded),
                                 static_cast<size_t>(PyBytes_Size(encoded)));
    Py_DECREF(encoded);

    return sipGetState(sipTransferObj);
%End

%ConvertFromTypeCode
    return PyUnicode_DecodeUTF8(sipCpp->data(),
                                static_cast<Py_ssize_t>(sipCpp->size()),
                                "surrogateescape");
%End
};

%MappedType std::vector<unsigned char> /TypeHintIn="Union[bytes, bytearray, memoryview]", TypeHintOut="bytes"/
{
%TypeHeaderCode
#include <vector>
%End

%ConvertToTypeCode
    // Accept any object that supports the buffer protocol, for example
    // bytes, bytearray or memoryview. A str is deliberately not accepted so
    // that SerialPort.Write(str) and SerialPort.Write(bytes) resolve to the
    // std::string and DataBuffer overloads respectively.
    if (sipIsErr == nullptr)
    {
        return PyObject_CheckBuffer(sipPy) && !PyUnicode_Check(sipPy);
    }

    Py_buffer view;

    if (PyObject_GetBuffer(sipPy, &view, PyBUF_SIMPLE) < 0)
    {
        *sipIsErr = 1;
        return 0;
    }

    const auto* first = static_cast<const unsigned char*>(view.buf);
    *sipCppPtr = new std::vector<unsigned char>(first, first + view.len);
    PyBuffer_Release(&view);

    return sipGetState(sipTransferObj);
%End

%ConvertFromTypeCode
    return PyBytes_FromStringAndSize(reinterpret_cast<const char*>(sipCpp->data()),
                                     static_cast<Py_ssize_t>(sipCpp->size()));
%End
};

%MappedType std::vector<std::string> /TypeHint="List[str]"/
{
%TypeHeaderCode
#include <string>
#include <vector>
%End

%ConvertToTypeCode
    if (sipIsErr == nullptr)
    {
        return PyList_Check(sipPy);
    }

    auto* strings = new std::vector<std::string>();

    for (Py_ssize_t i = 0; i < PyList_Size(sipPy); ++i)
    {
        PyObject* encoded = PyUnicode_AsEncodedString(PyList_GetItem(sipPy, i),
                                                      "utf-8", "surrogateescape");
        if (encoded == nullptr)
        {
            delete strings;
            *sipIsErr = 1;
            return 0;
        }

        strings->emplace_back(PyBytes_AsString(encoded),
                              static_cast<size_t>(PyBytes_Size(encoded)));
        Py_DECREF(encoded);
    }

    *sipCppPtr = strings;
    return sipGetState(sipTransferObj);
%End

%ConvertFromTypeCode
    PyObject* list = PyList_New(static_cast<Py_ssize_t>(sipCpp->size()));

    if (list == nullptr)
    {
        return nullptr;
    }

    for (size_t i = 0; i < sipCpp->size(); ++i)
    {
        const std::string& value = sipCpp->at(i);
        PyObject* item = PyUnicode_DecodeUTF8(value.data(),
                                              static_cast<Py_ssize_t>(value.size()),
                                              "surrogateescape");
        if (item == nullptr)
        {
            Py_DECREF(list);
            return nullptr;
        }

        PyList_SetItem(list, static_cast<Py_ssize_t>(i), item);
    }

    return list;
%End
};
