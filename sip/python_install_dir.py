"""Print where to install the libserial module, relative to an install prefix.

Usage: python3 python_install_dir.py PREFIX

Prints the site-packages (or, on Debian and Ubuntu, dist-packages) directory
under PREFIX that the running interpreter searches, for example
"lib/python3.12/dist-packages" for PREFIX=/usr/local on Ubuntu. Only
directories directly under PREFIX/lib* qualify, so that /usr/local/lib/...
is not chosen for PREFIX=/usr. If the interpreter searches no such directory,
prints the platlib directory of the standard posix_prefix scheme, for example
"lib/python3.12/site-packages", which then has to be added to PYTHONPATH.

Used by sip/CMakeLists.txt and configure.ac.
"""
import os
import sys
import sysconfig


def main():
    prefix = os.path.normpath(os.path.abspath(sys.argv[1]))
    for entry in sys.path:
        if os.path.basename(entry) not in ("site-packages", "dist-packages"):
            continue
        relative = os.path.relpath(os.path.normpath(os.path.abspath(entry)), prefix)
        if relative.startswith("lib"):
            print(relative)
            return
    print(sysconfig.get_path("platlib", "posix_prefix",
                             vars={"platbase": "", "base": ""}).lstrip("/"))


if __name__ == "__main__":
    main()
