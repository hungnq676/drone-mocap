"""Doc/ghi kenh dieu khien rieng cua OBSBOT (UVC extension unit 2, GUID 9a1e7291-...).

  python3 obsbot_xu.py dump            # doc moi selector cua 4 cam (chi doc)
  python3 obsbot_xu.py aioff <cong>    # tat AI tracking / auto framing (lenh cua Tiny 2, da thu chay duoc tren Meet SE)
Trang thai: selector 6 byte 24/28 khac 0 = AI dang bat.
"""
import ctypes
import fcntl
import glob
import os
import re
import sys

UNIT = 2
UVCIOC_CTRL_QUERY = 0xC0107521
SET_CUR, GET_CUR, GET_LEN, GET_INFO = 0x01, 0x81, 0x85, 0x86


class Query(ctypes.Structure):
    _fields_ = [("unit", ctypes.c_uint8), ("selector", ctypes.c_uint8), ("query", ctypes.c_uint8),
                ("size", ctypes.c_uint16), ("data", ctypes.POINTER(ctypes.c_uint8))]


def xu(fd, sel, query, size, data=b""):
    buf = (ctypes.c_uint8 * size).from_buffer_copy(data.ljust(size, b"\0"))
    q = Query(UNIT, sel, query, size, buf)
    fcntl.ioctl(fd, UVCIOC_CTRL_QUERY, q)
    return bytes(buf)


def cams():
    return {re.search(r"usb-0:([\d.]+):", p).group(1): p for p in sorted(glob.glob("/dev/v4l/by-path/*-video-index0"))}


def dump():
    for port, link in cams().items():
        fd = os.open(link, os.O_RDWR)
        print(f"== cong {port}")
        for sel in range(1, 8):
            try:
                n = int.from_bytes(xu(fd, sel, GET_LEN, 2), "little")
                info = xu(fd, sel, GET_INFO, 1)[0]
                cur = xu(fd, sel, GET_CUR, n).hex(" ") if info & 1 else "(khong doc duoc)"
                print(f"  sel {sel} len {n} info {info:#04x}: {cur}")
            except OSError as e:
                print(f"  sel {sel}: loi {e}")
        os.close(fd)


def aioff(port):
    fd = os.open(cams()[port], os.O_RDWR)
    before = xu(fd, 6, GET_CUR, 60)
    xu(fd, 6, SET_CUR, 60, bytes([0x16, 0x02, 0x00, 0x00]))  # tag 0x16 AI tracking: [tat, khung binh thuong]
    after = xu(fd, 6, GET_CUR, 60)
    print("truoc:", before.hex(" "))
    print("sau  :", after.hex(" "))
    os.close(fd)


if __name__ == "__main__":
    dump() if sys.argv[1] == "dump" else aioff(sys.argv[2])
