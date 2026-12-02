"""Save the client area of one explicitly selected WSLg window."""
import argparse
import ctypes as c
import re
import subprocess

import cv2
import numpy as np


class XImage(c.Structure):
    _fields_ = [(name, c.c_int) for name in ('width', 'height', 'xoffset', 'format')] + [
        ('data', c.c_void_p)] + [(name, c.c_int) for name in ('byte_order', 'bitmap_unit',
        'bitmap_bit_order', 'bitmap_pad', 'depth', 'bytes_per_line', 'bits_per_pixel')] + [
        (name, c.c_ulong) for name in ('red_mask', 'green_mask', 'blue_mask')]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('window')
    parser.add_argument('png')
    args = parser.parse_args()
    window = int(args.window, 0)
    info = subprocess.check_output(['xwininfo', '-id', hex(window)], text=True)
    width = int(re.search(r'Width: (\d+)', info)[1])
    height = int(re.search(r'Height: (\d+)', info)[1])
    x11 = c.CDLL('libX11.so.6')
    x11.XOpenDisplay.restype = c.c_void_p
    x11.XOpenDisplay.argtypes = [c.c_char_p]
    x11.XGetImage.restype = c.POINTER(XImage)
    x11.XGetImage.argtypes = [c.c_void_p, c.c_ulong, c.c_int, c.c_int, c.c_uint, c.c_uint,
                             c.c_ulong, c.c_int]
    x11.XDestroyImage.argtypes = [c.POINTER(XImage)]
    x11.XCloseDisplay.argtypes = [c.c_void_p]
    display = x11.XOpenDisplay(None)
    if not display:
        raise RuntimeError('WSLg X11 display is unavailable')
    image = x11.XGetImage(display, window, 0, 0, width, height, c.c_ulong(-1), 2)
    if not image:
        raise RuntimeError('could not capture X11 client')
    header = image.contents
    if header.bits_per_pixel != 32:
        raise RuntimeError('expected a 32-bit XRGB window')
    pixels = np.frombuffer(c.string_at(header.data, height*header.bytes_per_line), dtype=np.uint8)
    pixels = pixels.reshape(height, header.bytes_per_line)[:, :width*4].reshape(height, width, 4)
    bgr = cv2.cvtColor(pixels, cv2.COLOR_BGRA2BGR)
    x11.XDestroyImage(image)
    x11.XCloseDisplay(display)
    if not cv2.imwrite(args.png, bgr):
        raise RuntimeError('failed to save client capture')
    print(f'{width}x{height}, channel standard deviation {bgr.std():.2f}')


if __name__ == '__main__':
    main()
