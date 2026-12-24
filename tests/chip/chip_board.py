# Written by chip. The board that your test works with: the real design, simulated, with
# parts around it. The parts and what they read from the pins belong to chip.
#
#   from chip_board import Chip
#   chip = Chip()                                 # a fresh chip, after its reset
#   chip.set(ui_in=0x01); chip.step(10)           # inputs, and 10 clock cycles
#   chip.uo_out                                   # an output; an error if it is not known
#   u = chip.uart(rx="ui_in[3]", tx="uo_out[4]", baud=115200)
#   u.send(b"hi"); u.wait(2); assert u.data == b"hi"
#
# Pins that go both ways are written "uio[2]" if the design has uio_in, uio_out, uio_oe.
# What a part complains about makes the test fail, unless it is inside `with chip.faults():`.
import json
import os
import sys

if os.environ.get("CHIP_BOARD") != "1":
    raise ImportError("chip_board only works when chip runs the test")
_in = os.fdopen(os.dup(0), "r", encoding="utf-8", newline="\n")
_out = os.fdopen(os.dup(1), "w", encoding="utf-8", newline="\n")


class _Say:
    """print() goes to chip, in order with everything else."""
    encoding = "utf-8"

    def __init__(self):
        self.rest = ""

    def write(self, text):
        self.rest += text
        *lines, self.rest = self.rest.split("\n")
        for line in lines:
            _out.write(json.dumps({"do": "say", "text": line}) + "\n")
        return len(text)

    def flush(self):
        _out.flush()

    def isatty(self):
        return False


sys.stdout = _Say()


class BoardError(Exception):
    """The board cannot do that, or something never came."""


def _ask(what, **more):
    _out.write(json.dumps({"do": what, **more}) + "\n")
    _out.flush()
    line = _in.readline()
    if not line:
        raise SystemExit("chip has ended the test")
    a = json.loads(line)
    if "error" in a:
        raise BoardError(a["error"])
    if a.get("is"):
        Chip._is = a["is"]
    return a["got"]


def _plain(v):
    return list(v) if isinstance(v, (bytes, bytearray, tuple)) else v


class Part:
    """Something on the board. `items` is what it has read so far, as a list of dicts."""

    def __init__(self, chip, kind, options):
        self.chip = chip
        self.id = _ask("add", kind=kind, options={k: _plain(v) for k, v in options.items() if v is not None})

    def tell(self, what, **options):
        return _ask("tell", part=self.id, what=what, options={k: _plain(v) for k, v in options.items() if v is not None})

    @property
    def items(self):
        return _ask("items", part=self.id)

    @property
    def idle(self):
        return _ask("idle", part=self.id)

    def wait(self, count=1, most=200000):
        """Run until it has read this many things. BoardError if they do not come."""
        if not _ask("until", any=[{"part": self.id, "count": count}], most=most):
            raise BoardError(f"{type(self).__name__} has read {len(self.items)} things after {most} more cycles, and not {count}: {self.items[-5:]}")
        return self.items

    def finish(self, most=1000000):
        """Run until it has done everything that it was told."""
        if not _ask("until", any=[{"part": self.id, "idle": True}], most=most):
            raise BoardError(f"{type(self).__name__} is not done after {most} more cycles")


class Uart(Part):
    def send(self, data, gap_bits=0):
        self.tell("send", data=data, gap_bits=gap_bits)

    @property
    def data(self):
        return bytes(i["value"] & 255 for i in self.items)


class Memory(Part):
    def read(self, at, count=1):
        return bytes(self.tell("read", at=at, count=count))

    def write(self, at, data):
        self.tell("write", at=at, data=data)


class SpiTarget(Memory):
    def replies(self, data):
        self.tell("replies", data=data)


class SpiController(Part):
    def transfer(self, data, most=1000000):
        """Send bytes, and give back what came in at the same time."""
        n = self.tell("transfer", data=data)
        self.finish(most)
        return bytes(self.tell("got")[n - 1])


class I2cController(Part):
    def transfer(self, address, write=b"", read=0, most=3000000):
        """Gives back (bytes that were read, the acknowledges of address and written bytes)."""
        n = self.tell("transfer", address=address, write=write, read=read)
        self.finish(most)
        got = self.tell("got")[n - 1]
        # Without an acknowledge it stops, and nothing is read.
        head = 1 + len(write) + (1 if write and read else 0)
        return bytes(b for b, _ in got[head:]), [a for _, a in got[:head]]


class Sensor(Part):
    def celsius(self, value):
        self.tell("celsius", value=value)

    @property
    def rom(self):
        return bytes(self.tell("rom"))


class Sender(Part):
    def send(self, *args, **options):
        if args:
            options["data"] = args[0]
        self.tell("send", **options)


class JtagTarget(Part):
    @property
    def user(self):
        return self.tell("user")

    @user.setter
    def user(self, value):
        self.tell("set_user", value=value)


class SwdTarget(Part):
    def read(self, at):
        return self.tell("read", at=at)

    def write(self, at, value):
        self.tell("write", at=at, value=value)


class Usb(Part):
    def send(self, pid, data=None, **options):
        self.tell("send", pid=pid, data=data, **options)

    def reset(self, us=10):
        self.tell("reset", us=us)


class Pulses(Part):
    def play(self, steps):
        """Steps are (level, how long in ns)."""
        self.tell("play", steps=[[int(a), b] for a, b in steps])


class _Faults:
    def __enter__(self):
        _ask("allow", yes=True)

    def __exit__(self, *_):
        _ask("allow", yes=False)


class Chip:
    """The design on the board. A new Chip() is a fresh one, after its reset."""
    _is = None

    def __init__(self, mhz=None):
        got = _ask("new", mhz=mhz)
        self.__dict__["mhz"] = got["mhz"]
        # 0 is a calm board. On any other the clocks of the parts are off, and edges jitter.
        self.__dict__["seed"] = got["seed"]
        self.__dict__["pins"] = {n: {"input": i, "bits": w} for n, i, w in got["pins"]}

    def __getattr__(self, name):
        port = (Chip._is or {}).get("ports", {}).get(name)
        if port is None:
            raise AttributeError(f"the design has no pin {name}. It has {', '.join(self.__dict__.get('pins', {}))}")
        value, fog = port
        if fog:
            w = self.pins[name]["bits"]
            raise BoardError(f"{name} is not known: " + "".join("x" if fog >> i & 1 else str(value >> i & 1) for i in reversed(range(w))))
        return value

    def __setattr__(self, name, value):
        raise AttributeError(f"use chip.set({name}=...)")

    @property
    def cycle(self):
        return Chip._is["cycle"]

    @property
    def ns(self):
        return Chip._is["ns"]

    def bit(self, pin):
        """One bit, such as "uo_out[3]". The others may be unknown."""
        name, _, i = pin.partition("[")
        i = int(i.rstrip("]") or 0)
        value, fog = Chip._is["ports"][name]
        if fog >> i & 1:
            raise BoardError(f"{pin} is not known")
        return value >> i & 1

    def set(self, **ports):
        _ask("set", ports=ports)

    def reset(self, cycles=10, **ports):
        """Another reset, with these inputs already there while it lasts."""
        if ports:
            self.set(**ports)
        _ask("reset", n=int(cycles))

    def step(self, cycles=1):
        _ask("steps", n=int(cycles))

    def until(self, pin, value=1, most=100000):
        """Run until a pin such as "uo_out[0]" or a whole port has this value. True if it did."""
        what = {"pin": pin, "is": value} if "[" in pin or self.pins.get(pin, {"bits": 1})["bits"] == 1 else {"port": pin, "is": value}
        return _ask("until", any=[what], most=most)

    def edges(self, pin, since_ns=0):
        """Every change of one of the design's own pins: a list of (time in ns, new level)."""
        return [(t, v) for t, v in _ask("edges", pin=pin, **{"from": since_ns})]

    def faults(self):
        """`with chip.faults():` for a time in which the parts may complain, because the test provokes it."""
        return _Faults()

    def complaints(self):
        """Everything that the parts and the board have complained about so far."""
        return _ask("faults")

    # ---- what stands on the board ----

    def read_bus(self, bus, **options):
        """Only listens. The bus is uart, spi, i2c, onewire, can, ps2, jtag, swd, usb, manchester or ws2812."""
        return Part(self, "reader", {"bus": bus, **options})

    def uart(self, rx=None, tx=None, baud=115200, bits=8, parity="none", stop=1, invert=False):
        """The other end. rx is the pin where the chip listens, tx the one where it sends."""
        return Uart(self, "uart", dict(rx=rx, tx=tx, baud=baud, bits=bits, parity=parity, stop=stop, invert=invert))

    def spi_target(self, sck, cs, mosi=None, miso=None, mode=0, kind="fixed", **options):
        """A device that the chip talks to: kind "fixed" with replies, "registers", or "flash"."""
        return SpiTarget(self, "spi_target", dict(sck=sck, cs=cs, mosi=mosi, miso=miso, mode=mode, kind=kind, **options))

    def spi_controller(self, sck, cs=None, mosi=None, miso=None, mode=0, hz=1e6, **options):
        """Talks to the chip, which is the device."""
        return SpiController(self, "spi_controller", dict(sck=sck, cs=cs, mosi=mosi, miso=miso, mode=mode, hz=hz, **options))

    def i2c_memory(self, scl, sda, address=0x50, size=256, **options):
        """A 24xx memory. hz=100e3 or 400e3 also checks the times that the standard asks for."""
        return Memory(self, "i2c_memory", dict(scl=scl, sda=sda, address=address, size=size, **options))

    def i2c_controller(self, scl, sda, hz=100e3):
        return I2cController(self, "i2c_controller", dict(scl=scl, sda=sda, hz=hz))

    def onewire_sensor(self, dq, celsius=85.0, **options):
        """A DS18B20 thermometer."""
        return Sensor(self, "onewire_sensor", dict(dq=dq, celsius=celsius, **options))

    def can_node(self, tx, rx, rate=500e3, acknowledges=True):
        """Another node: tx is where the chip sends, rx where it hears the bus. send(data, id=...)"""
        return Sender(self, "can_node", dict(tx=tx, rx=rx, rate=rate, acknowledges=acknowledges))

    def ps2_keyboard(self, clk, data, khz=12.5):
        return Sender(self, "ps2_keyboard", dict(clk=clk, data=data, khz=khz))

    def ps2_host(self, clk, data):
        return Sender(self, "ps2_host", dict(clk=clk, data=data))

    def jtag_target(self, tck, tms, tdi, tdo, **options):
        return JtagTarget(self, "jtag_target", dict(tck=tck, tms=tms, tdi=tdi, tdo=tdo, **options))

    def swd_target(self, swclk, swdio, **options):
        return SwdTarget(self, "swd_target", dict(swclk=swclk, swdio=swdio, **options))

    def usb_peer(self, dp, dm, speed="full", **options):
        """send("SETUP", address=0, endpoint=0), send("DATA0", bytes), and reads all."""
        return Usb(self, "usb_peer", dict(dp=dp, dm=dm, speed=speed, **options))

    def manchester_sender(self, line, rate=10e6, **options):
        return Sender(self, "manchester_sender", dict(line=line, rate=rate, **options))

    def pulses(self, pin, rest=0, off=0.0):
        """Any edges that you like: play([(1, 500), (0, 1000)]) with times in ns."""
        return Pulses(self, "pulses", dict(pin=pin, rest=bool(rest), off=off))
