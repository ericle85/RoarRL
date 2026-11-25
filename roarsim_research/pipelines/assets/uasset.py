import json
import struct
import sys

from pak import Reader

NATIVE = {
    "Vector": ("<3f", ("X", "Y", "Z")),
    "Vector2D": ("<2f", ("X", "Y")),
    "Vector4": ("<4f", ("X", "Y", "Z", "W")),
    "Rotator": ("<3f", ("Pitch", "Yaw", "Roll")),
    "Quat": ("<4f", ("X", "Y", "Z", "W")),
    "LinearColor": ("<4f", ("R", "G", "B", "A")),
    "Color": ("<4B", ("B", "G", "R", "A")),
    "IntPoint": ("<2i", ("X", "Y")),
    "IntVector": ("<3i", ("X", "Y", "Z")),
    "Box": ("<6fB", ("MinX", "MinY", "MinZ", "MaxX", "MaxY", "MaxZ", "Valid")),
    "RichCurveKey": ("<3B6f", ("Interp", "Tangent", "TangentWeight", "Time", "Value", "Arrive", "ArriveW", "Leave", "LeaveW")),
    "PerPlatformFloat": ("<If", ("Cooked", "Value")),
    "PerPlatformInt": ("<Ii", ("Cooked", "Value")),
    "FrameNumber": ("<i", ("Value",)),
}


class Package:
    def __init__(self, header, body):
        r = Reader(header)
        assert r.take("<I") == 0x9E2A83C1
        legacy = r.take("<i")
        r.take("<i")
        self.version = r.take("<i")
        r.take("<i")
        r.raw(20 * r.take("<i"))
        self.header_size = r.take("<i")
        r.fstring()
        flags = r.take("<I")
        name_count, name_offset = r.take("<ii")
        if not flags & 0x80000000:
            r.fstring()
        r.take("<ii")
        export_count, export_offset, import_count, import_offset = r.take("<iiii")
        self.names = self.read_names(header, name_offset, name_count)
        self.imports = self.read_imports(header, import_offset, import_count)
        self.exports = self.read_exports(header, export_offset, export_count)
        self.body = body

    def read_names(self, data, offset, count):
        r = Reader(data, offset)
        def one(_):
            s = r.fstring()
            r.take("<HH")
            return s
        return [one(i) for i in range(count)]

    def fname(self, r):
        index, number = r.take("<ii")
        return self.names[index] + (f"_{number - 1}" if number else "")

    def read_imports(self, data, offset, count):
        r = Reader(data, offset)
        def one(_):
            self.fname(r)
            cls = self.fname(r)
            outer = r.take("<i")
            return {"class": cls, "outer": outer, "name": self.fname(r)}
        return [one(i) for i in range(count)]

    def read_exports(self, data, offset, count):
        r = Reader(data, offset)
        def one(_):
            cls, sup, tmpl, outer = r.take("<iiii")
            name = self.fname(r)
            r.take("<I")
            size, off = r.take("<qq")
            r.raw(12 + 16 + 4 + 8 + 4 + 16)
            return {"class": cls, "outer": outer, "name": name, "size": size, "offset": off}
        return [one(i) for i in range(count)]

    def ref(self, index):
        if index > 0:
            return self.exports[index - 1]["name"]
        if index < 0:
            return self.imports[-index - 1]["name"]
        return None

    def export_class(self, export):
        return self.ref(export["class"])

    def tag(self, r):
        name = self.fname(r)
        if name == "None":
            return None
        kind = self.fname(r)
        size, index = r.take("<ii")
        extra = {}
        if kind == "StructProperty":
            extra["struct"] = self.fname(r)
            r.raw(16)
        elif kind == "BoolProperty":
            extra["bool"] = r.take("<B")
        elif kind in ("ByteProperty", "EnumProperty"):
            extra["enum"] = self.fname(r)
        elif kind in ("ArrayProperty", "SetProperty"):
            extra["inner"] = self.fname(r)
        elif kind == "MapProperty":
            extra["inner"], extra["value"] = self.fname(r), self.fname(r)
        if r.take("<B"):
            r.raw(16)
        return {"name": name, "kind": kind, "size": size, "index": index, **extra}

    def properties(self, r, end):
        out = {}
        while r.pos < end:
            t = self.tag(r)
            if t is None:
                break
            start = r.pos
            try:
                value = self.value(r, t["kind"], t, t["size"])
            except Exception as e:
                value = f"<{t['kind']} {t['size']}B: {e}>"
            r.pos = start + t["size"]
            key = t["name"] + (f"[{t['index']}]" if t["index"] else "")
            out[key] = value
        return out

    def struct(self, r, name, size):
        if name in NATIVE:
            fmt, fields = NATIVE[name]
            return dict(zip(fields, r.take(fmt) if len(fields) > 1 else (r.take(fmt),)))
        if name == "Guid":
            return r.raw(16).hex()
        if name == "SoftObjectPath":
            return self.fname(r) + r.fstring()
        return self.properties(r, r.pos + size if size else len(r.data))

    def value(self, r, kind, t, size):
        if kind == "FloatProperty":
            return r.take("<f")
        if kind == "DoubleProperty":
            return r.take("<d")
        if kind in ("IntProperty",):
            return r.take("<i")
        if kind in ("UInt32Property",):
            return r.take("<I")
        if kind in ("Int64Property",):
            return r.take("<q")
        if kind == "BoolProperty":
            return bool(t.get("bool", r.take("<B") if size else 0))
        if kind == "ByteProperty":
            return r.take("<B") if t.get("enum", "None") == "None" and size == 1 else self.fname(r)
        if kind in ("EnumProperty", "NameProperty"):
            return self.fname(r)
        if kind == "StrProperty":
            return r.fstring()
        if kind in ("ObjectProperty", "ClassProperty", "WeakObjectProperty", "InterfaceProperty"):
            return self.ref(r.take("<i"))
        if kind == "SoftObjectProperty":
            return self.fname(r) + r.fstring()
        if kind == "TextProperty":
            return f"<text {size}B>"
        if kind == "StructProperty":
            return self.struct(r, t["struct"], size)
        if kind == "ArrayProperty":
            return self.array(r, t["inner"], size)
        return f"<{kind} {size}B>"

    def array(self, r, inner, size):
        end = r.pos + size
        count = r.take("<i")
        if inner == "StructProperty":
            it = self.tag(r)
            width = it["size"] // count if count else 0
            return [self.struct(r, it["struct"], width) for _ in range(count)]
        return [self.value(r, inner, {}, (end - r.pos) // count if count else 0) for _ in range(count)]

    def export_properties(self, export):
        start = export["offset"] - self.header_size
        r = Reader(self.body, start)
        return self.properties(r, start + export["size"])


def load(path_no_ext):
    return Package(open(path_no_ext + ".uasset", "rb").read(), open(path_no_ext + ".uexp", "rb").read())


def dump(path_no_ext, class_filter=""):
    p = load(path_no_ext)
    chosen = [e for e in p.exports if class_filter.lower() in (p.export_class(e) or "").lower() + e["name"].lower()]
    return {f"{e['name']} ({p.export_class(e)})": p.export_properties(e) for e in chosen}


if __name__ == "__main__":
    print(json.dumps(dump(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else ""), indent=1, default=str))
