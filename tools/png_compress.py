"""Recompresses the debugger's uncompressed PNG captures with zlib (workstation tool).

    python tools/png_compress.py <in.png> <out.png> [more pairs...]

The demo writes stored (uncompressed) deflate blocks so it needs no zlib; this shrinks the
files for the docs without changing a single pixel.
"""
import struct
import sys
import zlib


def chunks(data):
    pos = 8
    while pos < len(data):
        (length,) = struct.unpack(">I", data[pos:pos + 4])
        kind = data[pos + 4:pos + 8]
        yield kind, data[pos + 8:pos + 8 + length]
        pos += 12 + length


def chunk(kind, payload):
    return struct.pack(">I", len(payload)) + kind + payload + struct.pack(">I", zlib.crc32(kind + payload) & 0xFFFFFFFF)


def recompress(src, dst):
    data = open(src, "rb").read()
    assert data[:8] == b"\x89PNG\r\n\x1a\n", f"{src} is not a PNG"
    out, idat = [data[:8]], b""
    for kind, payload in chunks(data):
        if kind == b"IDAT":
            idat += payload
        elif kind == b"IEND":
            out.append(chunk(b"IDAT", zlib.compress(zlib.decompress(idat), 9)))
            out.append(chunk(b"IEND", b""))
        else:
            out.append(chunk(kind, payload))
    open(dst, "wb").write(b"".join(out))
    print(f"{dst}: {len(data) // 1024} KiB -> {sum(map(len, out)) // 1024} KiB")


if __name__ == "__main__":
    args = sys.argv[1:]
    for i in range(0, len(args) - 1, 2):
        recompress(args[i], args[i + 1])
