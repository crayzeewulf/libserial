#! /usr/bin/env python3
import ycm_core

def FlagsForFile( filename, **kwargs ):
    flags = [ '-Wall',
              '-Wextra',
              '-Werror',
              '-std=c++20',
              '-x', 'c++',
              '-I',
              '.',
              '-I',
              'src'
            ]

    return { 'flags': flags,
             'do_cache': True }

