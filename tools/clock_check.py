"""WSL 시계 속도 확인.  python3 tools/clock_check.py

tick이 10000에서 크게 벗어나 있으면 시계가 30초마다 건너뛰어 시뮬레이션이 1~3초씩 멈칫한다(2026-12-31, 10633에서 확인).
읽기만 한다. 고치는 방법은 docs/Runbook.md 5장.
"""
import ctypes
class T(ctypes.Structure):
    _fields_=[("modes",ctypes.c_uint),("offset",ctypes.c_long),("freq",ctypes.c_long),("maxerror",ctypes.c_long),("esterror",ctypes.c_long),("status",ctypes.c_int),("constant",ctypes.c_long),("precision",ctypes.c_long),("tolerance",ctypes.c_long),("sec",ctypes.c_long),("usec",ctypes.c_long),("tick",ctypes.c_long),("pad",ctypes.c_long*32)]
t=T(); ctypes.CDLL("libc.so.6").adjtimex(ctypes.byref(t)); print(f"tick {t.tick} (정상 10000): 시계 속도", "정상" if abs(t.tick - 10000) <= 50 else "이상. docs/Runbook.md 5장을 본다")
