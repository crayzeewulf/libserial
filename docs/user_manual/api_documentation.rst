API Documentation
=================

The API documentation is generated from the source code by Doxygen.

The CMake build generates it by default when LibSerial is the top-level
project (the ``LIBSERIAL_BUILD_DOCS`` option). It is written to
*build/docs/doxygen/html/* and installed with the library:

.. code-block:: bash

   cmake -B build
   cmake --build build --target docs

To generate this user manual using Sphinx, run:

.. code-block:: bash

   sphinx-build -b html docs/user_manual/ docs/html/

The Sphinx output will be located in the *docs/html/* directory.
