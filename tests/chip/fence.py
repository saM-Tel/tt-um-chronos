# Written by chip: python -I tests/chip/fence.py PROGRAM [ARGUMENTS]
# Runs a program that an AI wrote. It may read and write its own folder and
# Python itself, and has no network and no other programs. This is a fence and
# not a wall: it stops accidents and curiosity, not an expert with bad intentions.
import os
import runpy
import sys
import threading
import time

home = os.path.realpath(os.getcwd())
fold = os.path.normcase


def inside(path, places):
    try:
        p = fold(os.path.realpath(os.fsdecode(path)))
    except (TypeError, ValueError):
        return False
    return any(p == q or p.startswith(q.rstrip(os.sep) + os.sep) for q in places)


own = [fold(home)]
python = own + [fold(os.path.realpath(p)) for p in {sys.prefix, sys.base_prefix, sys.exec_prefix, os.path.dirname(os.__file__)} if p]
python += [fold(os.path.realpath(p)) for p in sys.path if p and os.path.isdir(p)]
python += [fold(os.path.realpath(p)) for p in (os.devnull, "/dev/urandom", "/usr/share/zoneinfo", "/etc/localtime") if os.path.exists(p)]
never = ("subprocess.", "socket.", "os.system", "os.exec", "os.posix_spawn", "os.spawn", "os.startfile", "os.fork", "ctypes.",
         "winreg.", "_winapi.CreateProcess", "urllib.", "http.", "ftplib.", "smtplib.", "webbrowser.", "pty.", "syslog.", "os.kill", "signal.pthread_kill")
touch = ("os.remove", "os.rename", "os.rmdir", "os.mkdir", "os.chmod", "os.chown", "os.link", "os.symlink", "os.truncate", "os.utime", "shutil.", "tempfile.")
look = ("os.listdir", "os.scandir", "os.chdir", "glob.")


def watch(event, args):
    if event == "open":
        path, mode, flags = (tuple(args) + (None, None, None))[:3]
        if isinstance(path, int) or path is None:
            return
        writes = any(c in (mode or "") for c in "wax+") or bool((flags or 0) & (os.O_WRONLY | os.O_RDWR | os.O_CREAT))
        if not inside(path, own if writes else python):
            raise PermissionError(f"chip lets this program only use its own folder, not {path}")
    elif event.startswith(never) or event == "import" and args and args[0] in ("ctypes", "_ctypes", "cffi"):
        raise PermissionError(f"chip does not let this program do that ({event})")
    elif event.startswith(touch) and not all(inside(a, own) for a in args if isinstance(a, (str, bytes))):
        raise PermissionError(f"chip lets this program only change its own folder ({event})")
    elif event.startswith(look) and args and isinstance(args[0], (str, bytes)) and not inside(args[0], python):
        raise PermissionError(f"chip lets this program only look at its own folder, not {args[0]}")


def small(size):
    """A program that went wrong must not take all the memory of the computer."""
    if os.name != "nt":
        import resource

        resource.setrlimit(resource.RLIMIT_DATA, (size, size))
        return
    import ctypes as c

    word, long, many = c.c_uint32, c.c_int64, c.c_size_t
    basic = [("a", long), ("b", long), ("flags", word), ("c", many), ("d", many), ("e", word), ("f", many), ("g", word), ("h", word)]
    first = type("Basic", (c.Structure,), {"_fields_": basic})
    rest = [("first", first), ("io", c.c_uint64 * 6), ("process", many), ("job", many), ("i", many), ("j", many)]
    limit = type("Limit", (c.Structure,), {"_fields_": rest})()
    limit.first.flags, limit.process = 0x100, size
    k = c.WinDLL("kernel32")
    k.CreateJobObjectW.restype = k.GetCurrentProcess.restype = c.c_void_p
    job = c.c_void_p(k.CreateJobObjectW(None, None))
    k.SetInformationJobObject(job, 9, c.byref(limit), c.sizeof(limit))
    k.AssignProcessToJobObject(job, c.c_void_p(k.GetCurrentProcess()))
    # Not every Windows keeps to that limit, so it is looked at from inside as well.
    now = type("Now", (c.Structure,), {"_fields_": [("a", word), ("b", word)] + [("m%d" % i, many) for i in range(8)]})()
    ask, me, there, long_, wait = k.K32GetProcessMemoryInfo, c.c_void_p(k.GetCurrentProcess()), c.byref(now), c.sizeof(now), time.sleep

    def look():
        while ask(me, there, word(long_)):
            if now.m6 > size:
                os.write(1, b"\nFAIL this program takes more memory than it may have\n")
                os._exit(86)
            wait(0.1)

    threading.Thread(target=look, daemon=True).start()
    for name in [n for n in sys.modules if n.split(".")[0] in ("ctypes", "_ctypes")]:
        del sys.modules[name]


if __name__ == "__main__":
    sys.dont_write_bytecode = True
    sys.argv = sys.argv[1:]
    sys.path[:0] = [home, os.path.join(home, "sw"), os.path.join(home, "tests"), os.path.join(home, "tests", "chip")]
    import ast, collections, dataclasses, enum, functools, itertools, json, math, random, re, struct, traceback  # noqa: E401,F401
    if sys.argv[0].endswith("against.py"):
        # These two load libraries of their own, which the fence would not allow later.
        try:
            import numpy  # noqa: F401
            import scipy.signal  # noqa: F401
        except ImportError:
            pass
    else:
        try:
            small(1 << 30)
        except (ImportError, OSError, ValueError, AttributeError):
            pass
    sys.addaudithook(watch)
    runpy.run_path(sys.argv[0], run_name="__main__")
