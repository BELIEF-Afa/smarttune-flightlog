"""Minimal ArduPilot DataFlash (.bin) reader — no external deps."""
import struct

_FMT = {
    'b': ('b', 1, 1.0), 'B': ('B', 1, 1.0), 'h': ('h', 2, 1.0), 'H': ('H', 2, 1.0),
    'i': ('i', 4, 1.0), 'I': ('I', 4, 1.0), 'f': ('f', 4, 1.0), 'd': ('d', 8, 1.0),
    'q': ('q', 8, 1.0), 'Q': ('Q', 8, 1.0),
    'n': ('4s', 4, None), 'N': ('16s', 16, None), 'Z': ('64s', 64, None),
    'c': ('h', 2, 0.01), 'C': ('H', 2, 0.01), 'e': ('i', 4, 0.01), 'E': ('I', 4, 0.01),
    'L': ('i', 4, 1e-7), 'M': ('B', 1, 1.0), 'a': ('32h', 64, 1.0), 'g': ('32H', 64, 1.0),
}


class Format:
    __slots__ = ('type', 'length', 'name', 'fmt', 'columns', 'struct', 'scale')

    def __init__(self):
        self.type = self.length = 0
        self.name = self.fmt = ''
        self.columns = []
        self.struct = None
        self.scale = []


def _build(fmt, hdr=3):
    parts, scale = [], []
    for ch in fmt.fmt:
        if ch == '*' or ch == '#':
            continue
        s, _n, sc = _FMT[ch]
        parts.append(s)
        scale.append(sc)
    try:
        st = struct.Struct('<' + ''.join(parts))
    except struct.error:
        fmt.struct = None
        return
    if st.size not in (fmt.length - 2, fmt.length - 3):
        fmt.struct = None
        return
    fmt.struct = st
    fmt.scale = scale


def read(path):
    data = open(path, 'rb').read()
    fmts = {}
    bf = Format()
    bf.type, bf.length, bf.name, bf.fmt = 0x80, 89, 'FMT', 'BBnNZ'
    bf.columns = ['Type', 'Length', 'Name', 'Format', 'Columns']
    _build(bf, 3)
    fmts[0x80] = bf
    out = []
    i = 0
    n = len(data)
    while i < n - 3:
        if data[i] != 0xA3:
            i += 1
            continue
        if data[i + 1] == 0x95:
            hdr, typ = 3, data[i + 2]
        else:
            hdr, typ = 2, data[i + 1]
        f = fmts.get(typ)
        if f is None or f.struct is None:
            i += 1
            continue
        total = f.length
        if i + total > n:
            break
        vals = f.struct.unpack_from(data, i + hdr)
        if f.scale:
            row = tuple(v if s is None or s == 1.0 else v * s for v, s in zip(vals, f.scale))
        else:
            row = vals
        out.append((f.name, row, i))
        if f.name == 'FMT':
            nf = Format()
            nf.type, nf.length = int(row[0]), int(row[1])
            name = row[2]
            nf.name = name.decode('ascii', 'ignore').rstrip('\x00') if isinstance(name, bytes) else str(name)
            fstr = row[3]
            nf.fmt = fstr.decode('ascii', 'ignore').rstrip('\x00') if isinstance(fstr, bytes) else str(fstr)
            cols = row[4]
            cols = cols.decode('ascii', 'ignore').rstrip('\x00') if isinstance(cols, bytes) else str(cols)
            nf.columns = cols.split(',')
            _build(nf)
            fmts[nf.type] = nf
        i += total
    return out, fmts
