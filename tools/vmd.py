"""Minimal VMD reader: bone keys (with bezier bytes), morph keys, camera keys."""
import struct


def _sjis(b):
    return b.split(b'\0', 1)[0].decode('cp932', errors='replace')


def load(path):
    b = open(path, 'rb').read()
    o = 0
    sig = b[o:o + 30]; o += 30
    if not sig.startswith(b'Vocaloid Motion Data'):
        raise ValueError('not VMD')
    namelen = 20 if b'0002' in sig else 10
    model = _sjis(b[o:o + namelen]); o += namelen
    out = dict(model=model, bones=[], morphs=[], cameras=[])

    def has(n):
        return o + n <= len(b)

    if has(4):
        n, = struct.unpack_from('<I', b, o); o += 4
        for _ in range(n):
            name = _sjis(b[o:o + 15]); o += 15
            frame, = struct.unpack_from('<I', b, o); o += 4
            pos = struct.unpack_from('<3f', b, o); o += 12
            rot = struct.unpack_from('<4f', b, o); o += 16
            interp = b[o:o + 64]; o += 64
            # VMD stores per channel (X,Y,Z,R): x1=b[c], y1=b[c+4], x2=b[c+8], y2=b[c+12]
            out['bones'].append(dict(name=name, frame=frame, pos=pos, rot=rot, interp=list(interp[:16])))
    if has(4):
        n, = struct.unpack_from('<I', b, o); o += 4
        for _ in range(n):
            name = _sjis(b[o:o + 15]); o += 15
            frame, w = struct.unpack_from('<If', b, o); o += 8
            out['morphs'].append(dict(name=name, frame=frame, weight=w))
    if has(4):
        n, = struct.unpack_from('<I', b, o); o += 4
        for _ in range(n):
            frame, dist = struct.unpack_from('<If', b, o); o += 8
            pos = struct.unpack_from('<3f', b, o); o += 12
            rot = struct.unpack_from('<3f', b, o); o += 12
            interp = list(b[o:o + 24]); o += 24
            fov, persp = struct.unpack_from('<IB', b, o); o += 5
            # camera channels (X,Y,Z,R,D,F): x1=b[c*4], x2=b[c*4+1], y1=b[c*4+2], y2=b[c*4+3]
            out['cameras'].append(dict(frame=frame, dist=dist, pos=pos, rot=rot, interp=interp, fov=fov, persp=persp))
    return out
