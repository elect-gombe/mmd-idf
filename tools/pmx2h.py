#!/usr/bin/env python3
"""PMX (+VMD) -> C header for the esp32 MMD renderer.

Emits geometry/texture data in the layout the scanline renderer already uses
(pointvec / polyvec / point_uv / bone_index / mixedbone / materiallist / texturelist)
plus the data the new runtime needs: bones (grant / IK / physics flags), IK links,
vertex morphs, rigid bodies + joints prepared for the light-weight physics, and
VMD bone / morph / camera keys with their bezier interpolation bytes.

usage: pmx2h.py model.pmx out.h [--vmd dance.vmd] [--camera cam.vmd]
                [--legacy-motion motion.h] [--drop 涙,紅潮1,紅潮2]
"""
import argparse, math, os, re, sys
import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pmx, vmd  # noqa: E402

KEY = 0xF81F            # transparent texel (alpha test)
LINEAR = [20, 20, 20, 20, 20, 20, 20, 20, 107, 107, 107, 107, 107, 107, 107, 107]


# ---------------------------------------------------------------- quaternion helpers
def qmul(a, b):
    ax, ay, az, aw = a; bx, by, bz, bw = b
    return (aw*bx + ax*bw + ay*bz - az*by, aw*by - ax*bz + ay*bw + az*bx,
            aw*bz + ax*by - ay*bx + az*bw, aw*bw - ax*bx - ay*by - az*bz)

def qconj(q): return (-q[0], -q[1], -q[2], q[3])

def qaxis(ax, ang):
    s = math.sin(ang/2); return (ax[0]*s, ax[1]*s, ax[2]*s, math.cos(ang/2))

def qeuler_yxz(r):   # MMD rigid/joint rotation: R = Ry * Rx * Rz
    return qmul(qmul(qaxis((0, 1, 0), r[1]), qaxis((1, 0, 0), r[0])), qaxis((0, 0, 1), r[2]))

def qrot(q, v):
    p = qmul(qmul(q, (v[0], v[1], v[2], 0.0)), qconj(q)); return p[:3]

def sub(a, b): return tuple(x - y for x, y in zip(a, b))
def norm(a): return math.sqrt(sum(x*x for x in a))


# ---------------------------------------------------------------- textures
def load_tex(path):
    im = Image.open(path).convert('RGBA')
    if im.size != (256, 256):
        im = im.resize((256, 256), Image.BILINEAR)
    a = np.asarray(im).astype(np.uint32)
    r, g, b, al = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    c = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
    c = np.where(c == KEY, KEY - 1, c)
    c = np.where(al < 128, KEY, c)
    return c[::-1].reshape(-1).astype(np.uint16), a  # bottom-up rows (renderer layout)


def emit_array(f, ctype, name, rows, per_line=1, fmt=str, dims=''):
    f.write(f'static const {ctype} {name}[]{dims} = {{\n')
    for i in range(0, len(rows), per_line):
        f.write('  ' + ','.join(fmt(r) for r in rows[i:i+per_line]) + ',\n')
    f.write('};\n')


def ff(x): return ('%.6g' % x) + ('' if 'e' in '%.6g' % x or '.' in '%.6g' % x else '.') + 'f'
def v3(v): return '{%s,%s,%s}' % tuple(ff(x) for x in v)
def v4(v): return '{%s,%s,%s,%s}' % tuple(ff(x) for x in v)


def cstr(s): return '"' + s.replace('\\', '\\\\').replace('"', '\\"') + '"'


# ---------------------------------------------------------------- legacy motion.h
LEG = re.compile(r'\{(-?\d+),\{([^}]*)\},\{([^}]*)\},(-?\d+)\},//\d+,(.*)$')

def load_legacy(path):
    keys = []
    for line in open(path, encoding='utf-8', errors='replace'):
        m = LEG.search(line.strip())
        if not m: continue
        fr = int(m.group(1))
        if fr < 0: continue
        keys.append(dict(name=m.group(5).strip(), frame=fr,
                         pos=tuple(float(x) for x in m.group(2).split(',')),
                         rot=tuple(float(x) for x in m.group(3).split(',')), interp=LINEAR))
    return keys


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pmx'); ap.add_argument('out')
    ap.add_argument('--vmd'); ap.add_argument('--camera'); ap.add_argument('--legacy-motion')
    ap.add_argument('--drop', default='涙,紅潮1,紅潮2')
    a = ap.parse_args()
    m = pmx.load(a.pmx)
    base = os.path.dirname(a.pmx)
    drop = set(x for x in a.drop.split(',') if x)
    V, F, M, B = m['vertices'], m['faces'], m['materials'], m['bones']
    NB = len(B)

    # ---- textures actually used
    texmap, tex_data, tex_rgba = {}, [], []
    for mat in M:
        if mat['name'] in drop or mat['tex'] < 0 or mat['tex'] in texmap: continue
        texmap[mat['tex']] = len(tex_data)
        d, rgba = load_tex(os.path.join(base, m['textures'][mat['tex']]))
        tex_data.append(d); tex_rgba.append(rgba)

    def nearest_texel(col):  # for untextured materials: point UVs at the closest opaque colour
        best = None
        for ti, rgba in enumerate(tex_rgba):
            rgb = rgba[..., :3].astype(np.float32); al = rgba[..., 3]
            d = ((rgb - np.array(col, np.float32)*255)**2).sum(-1) + (al < 128)*1e9
            y, x = np.unravel_index(np.argmin(d), d.shape)
            if best is None or d[y, x] < best[0]: best = (d[y, x], ti, x, y)
        _, ti, x, y = best
        return ti, ((x + .5)/256, (y + .5)/256)

    # ---- faces/materials, vertex remap (untextured materials get their own vertex copies)
    vmap, newv, faces, mats = {}, [], [], []
    fo = 0
    for mat in M:
        n = mat['nidx']; fidx = F[fo:fo+n]; fo += n
        if mat['name'] in drop: continue
        if mat['tex'] >= 0:
            tex, uvov = texmap[mat['tex']], None
        else:
            tex, uvov = nearest_texel(mat['diffuse'][:3])
        for t in range(0, n, 3):
            tri = []
            for vi in fidx[t:t+3]:
                key = (vi, uvov)
                if key not in vmap:
                    vmap[key] = len(newv); newv.append((vi, uvov))
                tri.append(vmap[key])
            faces.append(tri)
        mats.append((n//3, tex, mat['name']))
    orig2new = {}
    for ni, (vi, ov) in enumerate(newv):
        orig2new.setdefault(vi, []).append(ni)

    # ---- skinning (BDEF1/BDEF2 -> bone or mixed pair, weight in percent like the old data)
    mixed, mixidx, bidx = [], {}, []
    for vi, _ in newv:
        v = V[vi]
        bs, ws = v['bones'], v['weights']
        pairs = sorted([(w, b) for b, w in zip(bs, ws) if w > 0 and b >= 0], reverse=True)[:2]
        if len(pairs) == 1 or v['wtype'] == 0:
            bidx.append(pairs[0][1]); continue
        (w0, b0), (w1, b1) = pairs
        pct = int(round(100 * w1 / (w0 + w1)))
        if pct <= 0: bidx.append(b0); continue
        if pct >= 100: bidx.append(b1); continue
        k = (pct, b0, b1)
        if k not in mixidx: mixidx[k] = len(mixed); mixed.append(k)
        bidx.append(NB + mixidx[k])

    # ---- rigid bodies / physics plan
    RB, J = m['rigid_bodies'], m['joints']
    rq = [qeuler_yxz(r['rot']) for r in RB]
    phys_bone = set(r['bone'] for r in RB if r['mode'] != 0 and r['bone'] >= 0)
    dyn = [i for i, r in enumerate(RB) if r['mode'] != 0]
    jq = [qeuler_yxz(j['rot']) for j in J]

    # ---- motion
    name2bone = {b['name']: i for i, b in enumerate(B)}
    name2morph = {mo['name']: i for i, mo in enumerate(m['morphs'])}
    bkeys, mkeys, ckeys, src = [], [], [], 'none'
    if a.vmd:
        d = vmd.load(a.vmd); bkeys, mkeys, src = d['bones'], d['morphs'], os.path.basename(a.vmd)
        ckeys = d['cameras']
    elif a.legacy_motion:
        bkeys, src = load_legacy(a.legacy_motion), 'legacy ' + os.path.basename(a.legacy_motion)
    if a.camera:
        ckeys = vmd.load(a.camera)['cameras']
    tracks = {}
    miss = set()
    for k in bkeys:
        bi = name2bone.get(k['name'])
        if bi is None: miss.add(k['name']); continue
        tracks.setdefault(bi, {})[k['frame']] = k
    mtracks = {}
    for k in mkeys:
        mi = name2morph.get(k['name'])
        if mi is None: miss.add('morph:' + k['name']); continue
        mtracks.setdefault(mi, {})[k['frame']] = k
    ckeys = sorted({k['frame']: k for k in ckeys}.values(), key=lambda k: k['frame'])

    # ---- write
    with open(a.out, 'w', encoding='utf-8') as f:
        f.write('/* generated by tools/pmx2h.py from %s (motion: %s) -- do not edit */\n'
                % (os.path.basename(a.pmx), src))
        f.write('#pragma once\n#include "mmd_types.h"\n\n')
        f.write('#define MMD_NV %d\n#define MMD_NF %d\n#define MMD_NB %d\n#define MMD_NMIX %d\n'
                % (len(newv), len(faces), NB, len(mixed)))
        f.write('#define MMD_NTEX %d\n#define MMD_NMAT %d\n#define MMD_NIK %d\n#define MMD_NMORPH %d\n'
                % (len(tex_data), len(mats), sum(1 for b in B if 'ik' in b), len(m['morphs'])))
        f.write('#define MMD_NRB %d\n#define MMD_NDYN %d\n#define MMD_TEX_KEY 0x%04X\n\n' % (len(RB), len(dyn), KEY))
        emit_array(f, 'fvector3_t', 'pointvec', [V[vi]['pos'] for vi, _ in newv], 4, v3)
        emit_array(f, 'int', 'polyvec', [('{%d,%d,%d}' % tuple(t)) for t in faces], 8, dims='[3]')
        emit_array(f, 'fvector2_t', 'point_uv',
                   [(ov if ov is not None else V[vi]['uv']) for vi, ov in newv], 6,
                   lambda u: '{%s,%s}' % (ff(u[0]), ff(u[1])))
        emit_array(f, 'uint16_t', 'bone_index', bidx, 24)
        emit_array(f, 'mixedbone_t', 'mixedbone', mixed, 6, lambda k: '{%d,{%d,%d}}' % k)
        f.write('static mmd_material_t materiallist[] = {\n')
        for n, t, name in mats: f.write('  {%d,%d}, /* %s */\n' % (n, t, name))
        f.write('};\n')
        # textures, motion keys and morph items: inline, or (MMD_BLOB, the ESP32 build) pointers into the model
        # blob that tools/mkblob.cpp writes from this header and the firmware loads from its own flash partition
        f.write('#ifndef MMD_BLOB\n')
        for ti, d in enumerate(tex_data):
            f.write('static const uint16_t mmd_tex%d[65536] = {\n' % ti)
            for i in range(0, 65536, 32): f.write(','.join('0x%04x' % x for x in d[i:i+32]) + ',\n')
            f.write('};\n')
        f.write('static const uint16_t *texturelist[] = {%s};\n'
                % ','.join('mmd_tex%d' % i for i in range(len(tex_data))))
        f.write('#else\n')
        for ti in range(len(tex_data)): f.write('static const uint16_t *mmd_tex%d;\n' % ti)
        f.write('static const uint16_t *texturelist[%d];\n' % len(tex_data))
        f.write('#endif\n\n')

        # bones
        f.write('static const mmd_bone_t mmd_bones[] = {\n')
        for i, b in enumerate(B):
            fl = 0; g, gr = -1, 0.0
            if 'grant' in b:
                g, gr, rot, mov = b['grant']
                fl |= (MMD_GRANT_ROT if rot else 0) | (MMD_GRANT_MOVE if mov else 0)
            if 'ik' in b: fl |= MMD_IK
            if i in phys_bone: fl |= MMD_PHYS
            f.write('  {%d,%d,%s,%d,%s}, /* %d %s */\n' % (b['parent'], g, ff(gr), fl, v3(b['pos']), i, b['name']))
        f.write('};\n')
        iks, links = [], []
        for i, b in enumerate(B):
            if 'ik' not in b: continue
            ik = b['ik']; st = len(links)
            for l in ik['links']:
                links.append((l['bone'], 'lo' in l, l.get('lo', (0, 0, 0)), l.get('hi', (0, 0, 0))))
            iks.append((i, ik['target'], ik['loop'], ik['limit'], st, len(ik['links'])))
        emit_array(f, 'mmd_ik_t', 'mmd_iks', iks, 1, lambda k: '{%d,%d,%d,%s,%d,%d}' % (k[0], k[1], k[2], ff(k[3]), k[4], k[5]))
        emit_array(f, 'mmd_ik_link_t', 'mmd_ik_links', links, 1,
                   lambda l: '{%d,%d,%s,%s}' % (l[0], int(l[1]), v3(l[2]), v3(l[3])))

        # morphs (vertex morphs only; offsets duplicated onto every split copy of a vertex)
        items, mor = [], []
        for mo in m['morphs']:
            st = len(items)
            if mo['type'] == 1:
                for vi, off in mo['items']:
                    for ni in orig2new.get(vi, []): items.append((ni, off))
            mor.append((st, len(items) - st, mo['panel'], mo['name']))
        f.write('#define MMD_NMORPHV %d   /* distinct vertices touched by any morph */\n' % max(1, len(set(it[0] for it in items))))
        f.write('static const mmd_morph_t mmd_morphs[] = {\n')
        for st, n, panel, name in mor: f.write('  {%s,%d,%d,%d},\n' % (cstr(name), st, n, panel))
        f.write('};\n')
        f.write('#define MMD_NMORPHITEM %d\n#ifndef MMD_BLOB\n' % len(items))
        emit_array(f, 'mmd_morph_item_t', 'mmd_morph_items', items, 4, lambda it: '{%d,%s}' % (it[0], v3(it[1])))
        f.write('#else\nstatic const mmd_morph_item_t *mmd_morph_items;\n#endif\n')

        # rigid bodies
        f.write('static const mmd_rigid_t mmd_rigids[] = {\n')
        for i, r in enumerate(RB):
            f.write('  {%d,%d,%d,%d,%d,%s,%s,%s,%s,%s,%s,%s,%s}, /* %d %s */\n' % (
                r['bone'], r['group'], r['mask'], r['shape'], r['mode'], v3(r['size']), v3(r['pos']), v4(rq[i]),
                ff(r['mass']), ff(r['lin_damp']), ff(r['ang_damp']), ff(r['restitution']), ff(r['friction']), i, r['name']))
        f.write('};\n')
        f.write('#define MMD_NJOINT %d\n' % len(J))
        f.write('static const mmd_joint_t mmd_joints[] = {\n')
        for ji, j in enumerate(J):
            f.write('  {%d,%d,%s,%s,%s,%s,%s,%s,%s,%s}, /* %s */\n' % (
                j['a'], j['b'], v3(j['pos']), v4(jq[ji]), v3(j['lin_lo']), v3(j['lin_hi']),
                v3(j['ang_lo']), v3(j['ang_hi']), v3(j['spring_lin']), v3(j['spring_ang']), j['name']))
        f.write('};\n\n')

        # bone keys
        allk, tr = [], []
        for bi in sorted(tracks):
            ks = [tracks[bi][fr] for fr in sorted(tracks[bi])]
            tr.append((bi, len(allk), len(ks))); allk += ks
        f.write('#define MMD_NBKEY %d\n#define MMD_NBTRACK %d\n' % (len(allk), len(tr)))
        f.write('#ifndef MMD_BLOB\n')
        emit_array(f, 'mmd_bone_key_t', 'mmd_bkeys', allk, 1,
                   lambda k: '{%d,%s,%s,{%s}}' % (k['frame'], v3(k['pos']), v4(k['rot']), ','.join(map(str, k['interp']))))
        f.write('#else\nstatic const mmd_bone_key_t *mmd_bkeys;\n#endif\n')
        emit_array(f, 'mmd_track_t', 'mmd_btracks', tr, 6, lambda t: '{%d,%d,%d}' % t)
        allm, mtr = [], []
        for mi in sorted(mtracks):
            ks = [mtracks[mi][fr] for fr in sorted(mtracks[mi])]
            mtr.append((mi, len(allm), len(ks))); allm += ks
        f.write('#define MMD_NMKEY %d\n#define MMD_NMTRACK %d\n' % (len(allm), len(mtr)))
        emit_array(f, 'mmd_morph_key_t', 'mmd_mkeys', allm or [None], 6,
                   lambda k: '{%d,%s}' % (k['frame'], ff(k['weight'])) if k else '{0,0.f}')
        emit_array(f, 'mmd_track_t', 'mmd_mtracks', mtr or [None], 6, lambda t: '{%d,%d,%d}' % t if t else '{-1,0,0}')
        f.write('#define MMD_NCKEY %d\n' % len(ckeys))
        emit_array(f, 'mmd_cam_key_t', 'mmd_ckeys', ckeys or [None], 1,
                   lambda k: '{%d,%s,%s,%s,%d,%d,{%s}}' % (k['frame'], ff(k['dist']), v3(k['pos']), v3(k['rot']), k['fov'], k['persp'],
                                                        ','.join(map(str, k['interp']))) if k else '{0,0.f,{0,0,0},{0,0,0},30,0,{0}}')
        lastf = max([k['frame'] for k in allk] + [k['frame'] for k in allm] + [k['frame'] for k in ckeys] + [0])
        f.write('#define MMD_LAST_FRAME %d\n' % lastf)
        # the arrays that move to the blob, in blob order (type, name, element count)
        bl = ['X(uint16_t, mmd_tex%d, 65536)' % i for i in range(len(tex_data))]
        bl += ['X(mmd_bone_key_t, mmd_bkeys, MMD_NBKEY)', 'X(mmd_morph_item_t, mmd_morph_items, MMD_NMORPHITEM)']
        f.write('#define MMD_BLOB_LIST(X) %s\n' % ' '.join(bl))
        f.write('#define MMD_BLOB_TEXLIST() %s\n' % ' '.join('texturelist[%d] = mmd_tex%d;' % (i, i) for i in range(len(tex_data))))

    print('verts %d tris %d bones %d mixed %d tex %d mats %d morphs %d items %d rigid %d dyn %d'
          % (len(newv), len(faces), NB, len(mixed), len(tex_data), len(mats), len(m['morphs']), len(items), len(RB), len(dyn)))
    print('bone keys %d tracks %d, morph keys %d, camera keys %d, last frame %d (%s)'
          % (len(allk), len(tr), len(allm), len(ckeys), lastf, src))
    if miss: print('unmapped:', ' '.join(sorted(miss)))


MMD_GRANT_ROT, MMD_GRANT_MOVE, MMD_IK, MMD_PHYS = 1, 2, 4, 8

if __name__ == '__main__':
    main()
