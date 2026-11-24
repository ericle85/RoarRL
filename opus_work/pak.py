import fnmatch
import os
import struct
import sys
from functools import reduce


class Reader:
    def __init__(self, data, pos=0):
        self.data, self.pos = data, pos

    def take(self, fmt):
        values = struct.unpack_from(fmt, self.data, self.pos)
        self.pos += struct.calcsize(fmt)
        return values[0] if len(values) == 1 else values

    def raw(self, n):
        self.pos += n
        return self.data[self.pos - n:self.pos]

    def fstring(self):
        n = self.take("<i")
        if n == 0:
            return ""
        if n < 0:
            return self.raw(-n * 2)[:-2].decode("utf-16-le")
        return self.raw(n)[:-1].decode("utf-8", "replace")


def footer(f):
    f.seek(-221, os.SEEK_END)
    r = Reader(f.read(221))
    r.raw(17)
    magic, version, offset, size = r.take("<IIqq")
    assert magic == 0x5A6F12E1 and version == 11
    return offset, size


def read_at(f, offset, size):
    f.seek(offset)
    return f.read(size)


def encoded_offset(buf, at):
    r = Reader(buf, at)
    flags = r.take("<I")
    if flags & 0x3F == 0x3F:
        r.take("<I")
    return r.take("<I" if flags & (1 << 31) else "<Q")


def directory(f, index):
    r = Reader(index)
    mount = r.fstring()
    r.take("<iQ")
    if r.take("<i"):
        r.take("<qq20s")
    assert r.take("<i")
    dir_offset, dir_size = r.take("<qq")
    r.raw(20)
    encoded = r.raw(r.take("<i"))
    assert r.take("<i") == 0
    d = Reader(read_at(f, dir_offset, dir_size))
    def files(_):
        name = d.fstring()
        return [(mount + name + d.fstring(), d.take("<i")) for _ in range(d.take("<i"))]
    entries = [e for i in range(d.take("<i")) for e in files(i)]
    return {path.replace("../../../", ""): encoded_offset(encoded, at) for path, at in entries}


def entry_bytes(f, offset):
    f.seek(offset)
    r = Reader(f.read(53))
    _, size, usize, method = r.take("<qqqI")
    assert method == 0 and size == usize
    return read_at(f, offset + 53, size)


def open_pak(path):
    f = open(path, "rb")
    return f, directory(f, read_at(f, *footer(f)))


def extract(pak, patterns, out):
    f, files = open_pak(pak)
    chosen = sorted(p for p in files if any(fnmatch.fnmatch(p, pat) for pat in patterns))
    def write(n, p):
        dest = os.path.join(out, p)
        os.makedirs(os.path.dirname(dest), exist_ok=True)
        open(dest, "wb").write(entry_bytes(f, files[p]))
        return n + 1
    return reduce(write, chosen, 0)


if __name__ == "__main__":
    if sys.argv[1] == "list":
        print("\n".join(sorted(open_pak(sys.argv[2])[1])))
    else:
        print(extract(sys.argv[2], sys.argv[4:], sys.argv[3]))
