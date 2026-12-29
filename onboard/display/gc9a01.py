"""Minimal GC9A01 (240x240 round, RGB565) driver for the rover's Orange Pi Zero 2W.

Wiring (header pins): VCC 17, GND 20, SCL 23 (SPI1 clock), SDA 19 (SPI1 MOSI), CS 24 (SPI1 CS0),
DC 22, RST 18. Needs /dev/spidev1.0 (overlay spi1-cs0-spidev) and root (or spi/gpio group access).
As mounted, the screen's top faces the rover's front and its right the rover's right.
"""
import time

import gpiod
import spidev

W = H = 240
DC_LINE, RST_LINE = 262, 228          # header pins 22 and 18 (gpiochip0 line numbers)

_INIT = [
    (0xEF, []), (0xEB, [0x14]), (0xFE, []), (0xEF, []), (0xEB, [0x14]),
    (0x84, [0x40]), (0x85, [0xFF]), (0x86, [0xFF]), (0x87, [0xFF]), (0x88, [0x0A]), (0x89, [0x21]),
    (0x8A, [0x00]), (0x8B, [0x80]), (0x8C, [0x01]), (0x8D, [0x01]), (0x8E, [0xFF]), (0x8F, [0xFF]),
    (0xB6, [0x00, 0x20]), (0x36, [0x08]), (0x3A, [0x05]), (0x90, [0x08, 0x08, 0x08, 0x08]),
    (0xBD, [0x06]), (0xBC, [0x00]), (0xFF, [0x60, 0x01, 0x04]), (0xC3, [0x13]), (0xC4, [0x13]),
    (0xC9, [0x22]), (0xBE, [0x11]), (0xE1, [0x10, 0x0E]), (0xDF, [0x21, 0x0C, 0x02]),
    (0xF0, [0x45, 0x09, 0x08, 0x08, 0x26, 0x2A]), (0xF1, [0x43, 0x70, 0x72, 0x36, 0x37, 0x6F]),
    (0xF2, [0x45, 0x09, 0x08, 0x08, 0x26, 0x2A]), (0xF3, [0x43, 0x70, 0x72, 0x36, 0x37, 0x6F]),
    (0xED, [0x1B, 0x0B]), (0xAE, [0x77]), (0xCD, [0x63]),
    (0x70, [0x07, 0x07, 0x04, 0x0E, 0x0F, 0x09, 0x07, 0x08, 0x03]), (0xE8, [0x34]),
    (0x62, [0x18, 0x0D, 0x71, 0xED, 0x70, 0x70, 0x18, 0x0F, 0x71, 0xEF, 0x70, 0x70]),
    (0x63, [0x18, 0x11, 0x71, 0xF1, 0x70, 0x70, 0x18, 0x13, 0x71, 0xF3, 0x70, 0x70]),
    (0x64, [0x28, 0x29, 0xF1, 0x01, 0xF1, 0x00, 0x07]),
    (0x66, [0x3C, 0x00, 0xCD, 0x67, 0x45, 0x45, 0x10, 0x00, 0x00, 0x00]),
    (0x67, [0x00, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x54, 0x10, 0x32, 0x98]),
    (0x74, [0x10, 0x85, 0x80, 0x00, 0x00, 0x4E, 0x00]), (0x98, [0x3E, 0x07]),
    (0x35, []), (0x21, []),
]


class GC9A01:
    def __init__(self, bus=1, cs=0, hz=24_000_000):
        if hasattr(gpiod, "request_lines"):                    # libgpiod v2
            from gpiod.line import Direction, Value
            req = gpiod.request_lines("/dev/gpiochip0", consumer="gc9a01", config={
                (DC_LINE, RST_LINE): gpiod.LineSettings(direction=Direction.OUTPUT)})
            self._set = lambda ln, v: req.set_value(ln, Value.ACTIVE if v else Value.INACTIVE)
        else:                                                  # libgpiod v1
            chip = gpiod.Chip("gpiochip0")
            lines = {}
            for ln in (DC_LINE, RST_LINE):
                line = chip.get_line(ln)
                line.request(consumer="gc9a01", type=gpiod.LINE_REQ_DIR_OUT, default_vals=[1])
                lines[ln] = line
            self._set = lambda ln, v: lines[ln].set_value(1 if v else 0)
        self.spi = spidev.SpiDev()
        self.spi.open(bus, cs)
        self.spi.max_speed_hz = hz
        self.spi.mode = 0
        self.reset()

    def _cmd(self, c, data=()):
        self._set(DC_LINE, 0)
        self.spi.writebytes([c])
        if data:
            self._set(DC_LINE, 1)
            self.spi.writebytes2(bytes(data))

    def reset(self):
        for v, t in ((1, 0.01), (0, 0.01), (1, 0.12)):
            self._set(RST_LINE, v)
            time.sleep(t)
        for c, d in _INIT:
            self._cmd(c, d)
        self._cmd(0x11)
        time.sleep(0.12)
        self._cmd(0x29)
        time.sleep(0.02)

    def show_rgb565(self, buf):
        """buf: 240*240*2 bytes, big-endian RGB565, row by row."""
        self._cmd(0x2A, [0, 0, 0, W - 1])
        self._cmd(0x2B, [0, 0, 0, H - 1])
        self._set(DC_LINE, 0)
        self.spi.writebytes([0x2C])
        self._set(DC_LINE, 1)
        self.spi.writebytes2(buf)

    def show(self, img):
        """img: a 240x240 PIL image (any mode)."""
        import numpy as np
        a = np.asarray(img.convert("RGB"), dtype=np.uint16)
        v = ((a[..., 0] & 0xF8) << 8) | ((a[..., 1] & 0xFC) << 3) | (a[..., 2] >> 3)
        self.show_rgb565(v.astype(">u2").tobytes())

    def off(self):
        self._cmd(0x28)                                         # display off
        self._cmd(0x10)                                         # sleep in
