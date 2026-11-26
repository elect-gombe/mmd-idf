"""Minimal PMX 2.0/2.1 reader (enough for vertices/faces/materials/bones/morphs/rigid bodies/joints)."""
import struct

class R:
    def __init__(s, b): s.b, s.o = b, 0
    def u(s, f):
        v = struct.unpack_from('<' + f, s.b, s.o); s.o += struct.calcsize('<' + f)
        return v if len(v) > 1 else v[0]
    def raw(s, n): v = s.b[s.o:s.o+n]; s.o += n; return v

def load(path):
    r = R(open(path, 'rb').read())
    assert r.raw(4) == b'PMX ', 'not PMX'
    ver = r.u('f'); n = r.u('B'); g = list(r.raw(n))
    enc = 'utf-16-le' if g[0] == 0 else 'utf-8'
    addv, vis, tis, mis, bis, mois, ris = g[1:8]
    def text(): return r.raw(r.u('i')).decode(enc, errors='replace')
    def idx(sz, unsigned=False):
        f = {1: 'b', 2: 'h', 4: 'i'}[sz]
        return r.u(f.upper() if unsigned and sz < 4 else f)
    vi = lambda: idx(vis, True); ti = lambda: idx(tis); mi = lambda: idx(mis)
    bi = lambda: idx(bis); moi = lambda: idx(mois); ri = lambda: idx(ris)
    m = {'version': ver}
    m['name'] = text(); m['name_en'] = text(); m['comment'] = text(); m['comment_en'] = text()
    V = []
    for _ in range(r.u('i')):
        pos = r.u('3f'); nrm = r.u('3f'); uv = r.u('2f'); r.raw(16 * addv)
        w = r.u('B')
        if w == 0: bones, ws = [bi()], [1.0]
        elif w == 1: b = [bi(), bi()]; a = r.u('f'); bones, ws = b, [a, 1 - a]
        elif w in (2, 4): bones = [bi() for _ in range(4)]; ws = list(r.u('4f'))
        elif w == 3:
            b = [bi(), bi()]; a = r.u('f'); r.u('9f'); bones, ws = b, [a, 1 - a]
        edge = r.u('f')
        V.append(dict(pos=pos, nrm=nrm, uv=uv, wtype=w, bones=bones, weights=ws))
    m['vertices'] = V
    m['faces'] = [vi() for _ in range(r.u('i'))]
    m['textures'] = [text() for _ in range(r.u('i'))]
    M = []
    for _ in range(r.u('i')):
        d = dict(name=text(), name_en=text(), diffuse=r.u('4f'), specular=r.u('3f'), spec_pow=r.u('f'),
                 ambient=r.u('3f'), flags=r.u('B'), edge_col=r.u('4f'), edge_size=r.u('f'),
                 tex=ti(), sphere=ti(), sphere_mode=r.u('B'))
        shared = r.u('B'); d['toon'] = ('shared', r.u('B')) if shared else ti()
        d['memo'] = text(); d['nidx'] = r.u('i'); M.append(d)
    m['materials'] = M
    B = []
    for _ in range(r.u('i')):
        d = dict(name=text(), name_en=text(), pos=r.u('3f'), parent=bi(), layer=r.u('i'))
        fl = r.u('H'); d['flags'] = fl
        d['tail'] = r.u('3f') if not fl & 1 else bi()
        if fl & 0x300: d['grant'] = (bi(), r.u('f'), bool(fl & 0x100), bool(fl & 0x200))
        if fl & 0x400: d['fixed_axis'] = r.u('3f')
        if fl & 0x800: d['local_axis'] = (r.u('3f'), r.u('3f'))
        if fl & 0x2000: d['ext_parent'] = r.u('i')
        if fl & 0x20:
            ik = dict(target=bi(), loop=r.u('i'), limit=r.u('f'), links=[])
            for _ in range(r.u('i')):
                l = dict(bone=bi()); 
                if r.u('B'): l['lo'] = r.u('3f'); l['hi'] = r.u('3f')
                ik['links'].append(l)
            d['ik'] = ik
        B.append(d)
    m['bones'] = B
    MO = []
    for _ in range(r.u('i')):
        d = dict(name=text(), name_en=text(), panel=r.u('B'), type=r.u('B'), items=[])
        for _ in range(r.u('i')):
            t = d['type']
            if t == 0: d['items'].append((moi(), r.u('f')))
            elif t == 1: d['items'].append((vi(), r.u('3f')))
            elif t == 2: d['items'].append((bi(), r.u('3f'), r.u('4f')))
            elif 3 <= t <= 7: d['items'].append((vi(), r.u('4f')))
            elif t == 8: d['items'].append((mi(), r.u('B'), r.u('4f'), r.u('3f'), r.u('f'), r.u('3f'),
                                          r.u('4f'), r.u('f'), r.u('4f'), r.u('4f'), r.u('4f')))
            elif t == 9: d['items'].append((moi(), r.u('f')))
            elif t == 10: d['items'].append((ri(), r.u('B'), r.u('3f'), r.u('3f')))
        MO.append(d)
    m['morphs'] = MO
    for _ in range(r.u('i')):  # display frames
        text(); text(); r.u('B')
        for _ in range(r.u('i')):
            (bi if r.u('B') == 0 else moi)()
    RB = []
    for _ in range(r.u('i')):
        RB.append(dict(name=text(), name_en=text(), bone=bi(), group=r.u('B'), mask=r.u('H'),
                       shape=r.u('B'), size=r.u('3f'), pos=r.u('3f'), rot=r.u('3f'), mass=r.u('f'),
                       lin_damp=r.u('f'), ang_damp=r.u('f'), restitution=r.u('f'), friction=r.u('f'),
                       mode=r.u('B')))
    m['rigid_bodies'] = RB
    J = []
    for _ in range(r.u('i')):
        d = dict(name=text(), name_en=text(), type=r.u('B'), a=ri(), b=ri(), pos=r.u('3f'), rot=r.u('3f'),
                 lin_lo=r.u('3f'), lin_hi=r.u('3f'), ang_lo=r.u('3f'), ang_hi=r.u('3f'),
                 spring_lin=r.u('3f'), spring_ang=r.u('3f'))
        J.append(d)
    m['joints'] = J
    return m
