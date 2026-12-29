import ctypes as ct
import itertools
import math
import os
from pathlib import Path
import re


class VectorInfo(ct.Structure):
    _fields_ = [
        ("name", ct.c_char_p),
        ("type", ct.c_int),
        ("flags", ct.c_short),
        ("real", ct.POINTER(ct.c_double)),
        ("complex", ct.c_void_p),
        ("length", ct.c_int),
    ]


class Ngspice:
    def __init__(self, library):
        self.output = []
        callback_type = ct.CFUNCTYPE(ct.c_int, ct.c_char_p, ct.c_int, ct.c_void_p)
        self.callback = callback_type(self.receive)
        if os.name == "nt":
            with os.add_dll_directory(str(library.parent)):
                self.api = ct.CDLL(str(library))
        else:
            self.api = ct.CDLL(str(library))
        self.api.ngSpice_Init.argtypes = [callback_type] + [ct.c_void_p] * 6
        self.api.ngSpice_Circ.argtypes = [ct.POINTER(ct.c_char_p)]
        self.api.ngSpice_Command.argtypes = [ct.c_char_p]
        self.api.ngGet_Vec_Info.argtypes = [ct.c_char_p]
        self.api.ngGet_Vec_Info.restype = ct.POINTER(VectorInfo)
        assert self.api.ngSpice_Init(self.callback, None, None, None, None, None, None) == 0

    def receive(self, data, _identifier, _user):
        if data:
            self.output.append(data.decode("ascii", errors="replace"))
        return 0

    def read_vector(self, name):
        vector = self.api.ngGet_Vec_Info(name.encode("ascii"))
        if not vector or not vector.contents.real:
            raise ValueError(f"No real ngspice vector for {name}")
        return vector.contents.real[:vector.contents.length]

    def solve(self, text, nodes):
        self.output.clear()
        lines=[x.encode('ascii') for x in text.strip().splitlines()]
        circuit=(ct.c_char_p*(len(lines)+1))(*lines,None)
        if self.api.ngSpice_Circ(circuit) or self.api.ngSpice_Command(b'run'):
            raise RuntimeError('\n'.join(self.output))
        log='\n'.join(self.output)
        if 'aborted' in log.lower() or 'error:' in log.lower():
            raise RuntimeError(log)
        data=[self.read_vector(v) for v in ['time']+nodes]
        self.api.ngSpice_Command(b'destroy all')
        self.api.ngSpice_Command(b'remcirc')
        return data,log
