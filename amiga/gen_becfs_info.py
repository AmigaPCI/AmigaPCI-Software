#!/usr/bin/env python3
"""
Generate becfs.info, the Workbench tool icon for becfs.

The icon is a classic (OS 2.x+ palette, 2 bitplane) icon which works on
all Workbench versions. The image shows a USB stick next to an Amiga
drive. Tool types are listed disabled (in parentheses) so that the user
can enable them with the Workbench Information window.

Usage: gen_becfs_info.py [output_file]
"""
import struct
import sys

# Pen: . = 0 grey, # = 1 black, w = 2 white, b = 3 blue
IMAGE = [
    "....................................................",
    "....................................................",
    "........###########.................................",
    "........#wwwwwwwww#.................................",
    "........#w##w##ww##.................................",
    "........#wwwwwwwww#.................................",
    "........#w##w##ww##.................................",
    "........#wwwwwwwww#..........#######################",
    "......###############........#wwwwwwwwwwwwwwwwwwwww#",
    "......#bbbbbbbbbbbbb#........#w...................b#",
    "......#bbbbbbbbbbbbb#........#w..#############....b#",
    "......#bbbbbbwbbbbbb#........#w..#bbbbbbbbbbb#....b#",
    "......#bbbbbwwwbbbbb#........#w..#############....b#",
    "......#bbbbwwwwwbbbb#........#w...................b#",
    "......#bbbbbbwbbbbbb#.....bb.#w...................b#",
    "......#bwwbbbwbbbwwb#....bbbb#w..............wwww.b#",
    "......#bwwbbbwbbbwwb#bbbbbbbb#w..............####.b#",
    "......#bbwbbbwbbbwbb#....bbbb#w...................b#",
    "......#bbbwbbwbbwbbb#.....bb.#wbbbbbbbbbbbbbbbbbbbb#",
    "......#bbbbwbwbwbbbb#........#######################",
    "......#bbbbbwwwbbbbb#...............................",
    "......#bbbbbbwbbbbbb#...............................",
    "......#bbbbbwwwbbbbb#...............................",
    "......#bbbbbwwwbbbbb#...............................",
    "......#bbbbbbbbbbbbb#...............................",
    ".......#############................................",
    "....................................................",
]

TOOLTYPES = [
    "(DEBUG)",
    "(DEBUG=SERIAL)",
    "(TIMELIMIT)",
]
STACK_SIZE = 8192

WB_DISKMAGIC = 0xe310
WB_DISKVERSION = 1
WB_DISKREVISION = 1
WBTOOL = 3
NO_ICON_POSITION = 0x80000000
GFLG_GADGHCOMP = 0x0000
GFLG_GADGIMAGE = 0x0004
GACT_RELVERIFY = 0x0001
GACT_IMMEDIATE = 0x0002
GTYP_BOOLGADGET = 0x0001
PENS = {".": 0, "#": 1, "w": 2, "b": 3}


def image_data(rows, depth):
    width = len(rows[0])
    words = (width + 15) // 16
    data = b""
    for plane in range(depth):
        for row in rows:
            assert len(row) == width, row
            bits = 0
            for x in range(words * 16):
                pen = PENS[row[x]] if x < width else 0
                bits = (bits << 1) | ((pen >> plane) & 1)
            data += bits.to_bytes(words * 2, "big")
    return data


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "becfs.info"
    width = len(IMAGE[0])
    height = len(IMAGE)
    depth = 2

    # struct Gadget (44 bytes); the GadgetRender pointer only needs to be
    # non-zero to indicate that an Image follows.
    gadget = struct.pack(">IhhhhHHHIIIIIHI",
                         0,                             # NextGadget
                         0, 0, width, height,           # Left, Top, W, H
                         GFLG_GADGIMAGE | GFLG_GADGHCOMP,
                         GACT_RELVERIFY | GACT_IMMEDIATE,
                         GTYP_BOOLGADGET,
                         1,                             # GadgetRender
                         0,                             # SelectRender
                         0, 0, 0,                       # Text, MutEx, Special
                         0,                             # GadgetID
                         WB_DISKREVISION)               # UserData
    # struct DiskObject (78 bytes)
    dobj = struct.pack(">HH", WB_DISKMAGIC, WB_DISKVERSION) + gadget
    dobj += struct.pack(">BBIIIIIII",
                        WBTOOL, 0,
                        0,                              # DefaultTool
                        1 if TOOLTYPES else 0,          # ToolTypes
                        NO_ICON_POSITION, NO_ICON_POSITION,
                        0,                              # DrawerData
                        0,                              # ToolWindow
                        STACK_SIZE)
    assert len(dobj) == 78
    # struct Image (20 bytes) followed by plane data
    img = struct.pack(">hhhhhIBBI", 0, 0, width, height, depth,
                      1, (1 << depth) - 1, 0, 0)
    img += image_data(IMAGE, depth)

    tt = b""
    if TOOLTYPES:
        tt = struct.pack(">I", (len(TOOLTYPES) + 1) * 4)
        for t in TOOLTYPES:
            s = t.encode("latin-1") + b"\0"
            tt += struct.pack(">I", len(s)) + s

    with open(out, "wb") as f:
        f.write(dobj + img + tt)


if __name__ == "__main__":
    main()
