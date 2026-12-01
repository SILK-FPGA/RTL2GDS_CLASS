#!/usr/bin/env python3
"""Kiểm tra floorplan + lưới nguồn quanh macro TRƯỚC khi chạy flow (không cần OpenROAD).

Tính lại đúng những gì LibreLane sẽ làm ở các bước:
  13-openroad-floorplan  : khung core, hàng cell
  17-odb-manualmacroplacement : khung macro sau khi xoay
  18-openroad-cutrows    : hàng cell bị macro + halo cắt thành đoạn trái / phải
  21-openroad-generatepdn: vị trí strap met4 VPWR / VGND
rồi kiểm tra:
  [A] macro nằm trong core
  [B] mỗi đoạn hàng bị cắt có strap met4 của CẢ HAI net nằm trọn bên trong
      (thiếu -> rail đoạn đó hở nguồn, lỗi PSM-0069 ở bước 21)
  [C] pin macro quay về phía nào, còn bao nhiêu chỗ trước mặt pin
  [D] SRAM nối nguồn kiểu nào theo hướng đặt, bao nhiêu cặp strap met4 đi qua macro

Cách dùng (từ thư mục gốc project):
  python3 scripts/floorplan_check.py config_sram_v4_N_top.json
  python3 scripts/floorplan_check.py runs/<tag>/resolved.json
  python3 scripts/floorplan_check.py config.json --orient W --loc 15 49     # thử vị trí khác
  python3 scripts/floorplan_check.py config.json --scan                     # quét mọi hướng + vị trí
  python3 scripts/floorplan_check.py config.json --lef khac.lef --scan      # quét macro KHÁC trên đúng die/core/PDN thật của project này

Muốn quét độc lập theo macro, không gắn với project nào (ước lượng nhanh, core giả lập) -> dùng
scripts/scan_pdn_strap.py thay vì file này.
"""
import argparse, json, math, os, re, sys

SITE_W, ROW_H = 0.46, 2.72                 # sky130_fd_sc_hd unithd
DEF_MARGIN = dict(LEFT_MARGIN_MULT=12, RIGHT_MARGIN_MULT=12, TOP_MARGIN_MULT=4, BOTTOM_MARGIN_MULT=4)
DEF_PDN = dict(PDN_VWIDTH=1.6, PDN_VSPACING=1.7, PDN_VPITCH=153.6, PDN_VOFFSET=16.32,
               FP_MACRO_HORIZONTAL_HALO=10, FP_MACRO_VERTICAL_HALO=10)
ROTATED = ('W', 'E', 'FW', 'FE')
ODB = {'N': 'R0', 'W': 'R90', 'S': 'R180', 'E': 'R270', 'FN': 'MY', 'FS': 'MX', 'FW': 'MXR90', 'FE': 'MYR90'}


def xform(o, W, H):
    """điểm (x,y) trong macro gốc -> toạ độ tương đối trong khung đã xoay (góc dưới-trái = 0,0)"""
    return {'N': lambda x, y: (x, y), 'S': lambda x, y: (W - x, H - y),
            'W': lambda x, y: (H - y, x), 'E': lambda x, y: (y, W - x),
            'FN': lambda x, y: (W - x, y), 'FS': lambda x, y: (x, H - y),
            'FW': lambda x, y: (y, x), 'FE': lambda x, y: (H - y, W - x)}[o]


def read_lef(path):
    t = open(path).read()
    W, H = map(float, re.search(r'SIZE\s+([\d.]+)\s+BY\s+([\d.]+)', t).groups())
    pins = []
    for name, body in re.findall(r'PIN (\S+)(.*?)END \1', t, re.S):
        if re.search(r'USE (POWER|GROUND)', body):
            continue
        r = re.search(r'RECT\s+([\d.-]+)\s+([\d.-]+)\s+([\d.-]+)\s+([\d.-]+)', body)
        if r:
            x1, y1, x2, y2 = map(float, r.groups())
            pins.append(((x1 + x2) / 2, (y1 + y2) / 2))
    return W, H, pins


def load_cfg(path):
    c = json.load(open(path))
    m = c.get('MACROS') or {}
    if not m:
        sys.exit('Config không có MACROS')
    name, mac = next(iter(m.items()))
    inst, place = next(iter(mac['instances'].items()))
    base = os.path.dirname(os.path.abspath(path))
    lef = mac['lef'][0].replace('dir::', '')
    if not os.path.isabs(lef):
        for cand in (os.path.join(base, lef), os.path.join(base, '..', lef), os.path.join(base, '..', '..', lef), lef):
            if os.path.exists(cand):
                lef = cand
                break
    g = lambda k: c.get(k) if c.get(k) is not None else DEF_MARGIN.get(k, DEF_PDN.get(k))
    return c, inst, place, lef, g


def core_box(die, g):
    x0 = die[0] + g('LEFT_MARGIN_MULT') * SITE_W
    y0 = die[1] + g('BOTTOM_MARGIN_MULT') * ROW_H
    nsite = math.floor((die[2] - g('RIGHT_MARGIN_MULT') * SITE_W - x0) / SITE_W + 1e-6)
    nrow = math.floor((die[3] - g('TOP_MARGIN_MULT') * ROW_H - y0) / ROW_H + 1e-6)
    return x0, y0, x0 + nsite * SITE_W, y0 + nrow * ROW_H


def straps(core, g):
    """vị trí (x trái, x phải) của từng strap met4 VPWR và VGND"""
    w, sp, pitch, off = g('PDN_VWIDTH'), g('PDN_VSPACING'), g('PDN_VPITCH'), g('PDN_VOFFSET')
    vp, vg = [], []
    k = 0
    while True:
        c = core[0] + off + k * pitch            # tâm strap VPWR (khớp DEF: 5.52 + 15 + 50k)
        if c - w / 2 > core[2]:
            break
        vp.append((c - w / 2, c + w / 2))
        cg = c + w + sp
        if cg - w / 2 <= core[2]:
            vg.append((cg - w / 2, cg + w / 2))
        k += 1
    return vp, vg


MARGIN = 0.5   # strap phải nằm trong đoạn hàng, cách mép ít nhất chừng này (µm) để chắc đặt được via


def analyse(c, g, W, H, pins, orient, loc, quiet=False):
    die = c['DIE_AREA']
    core = core_box(die, g)
    hh, vh = g('FP_MACRO_HORIZONTAL_HALO'), g('FP_MACRO_VERTICAL_HALO')
    w, h = (H, W) if orient in ROTATED else (W, H)
    mx1, my1 = loc
    mx2, my2 = mx1 + w, my1 + h
    out = {'ok': True, 'warn': [], 'lines': []}
    P = out['lines'].append
    P(f"Die {die[2]:g} x {die[3]:g}; core x {core[0]:.2f}..{core[2]:.2f}, y {core[1]:.2f}..{core[3]:.2f}")
    P(f"u_sram {orient} ({ODB[orient]}) tại ({mx1:g}, {my1:g}) -> khung x {mx1:.2f}..{mx2:.2f}, y {my1:.2f}..{my2:.2f}")

    # [A] trong core
    if mx1 < core[0] or my1 < core[1] or mx2 > core[2] or my2 > core[3]:
        out['ok'] = False
        P(f"[A] LỖI: macro thò ra ngoài core")
    else:
        P("[A] OK: macro nằm trong core")

    # đoạn hàng bị cắt (cách OpenROAD cut_rows làm: snap theo site)
    nsite = round((core[2] - core[0]) / SITE_W)
    left_n = math.floor((mx1 - hh - core[0]) / SITE_W + 1e-6)
    right_s = math.ceil((mx2 + hh - core[0]) / SITE_W - 1e-6)
    segs = []
    if left_n > 0:
        segs.append(('trái', core[0], core[0] + left_n * SITE_W))
    if right_s < nsite:
        segs.append(('phải', core[0] + right_s * SITE_W, core[2]))
    rows_cut = [core[1] + i * ROW_H for i in range(round((core[3] - core[1]) / ROW_H))
                if core[1] + (i + 1) * ROW_H > my1 - vh and core[1] + i * ROW_H < my2 + vh]
    if rows_cut:
        P(f"    hàng bị cắt: y {rows_cut[0]:.2f}..{rows_cut[-1] + ROW_H:.2f} ({len(rows_cut)} hàng)")

    # [B] strap trong từng đoạn
    vp, vg = straps(core, g)
    for side, a, b in segs:
        P(f"[B] đoạn {side}: x {a:.2f}..{b:.2f} (rộng {b - a:.2f} µm)")
        for net, lst in (('VPWR', vp), ('VGND', vg)):
            full = [s for s in lst if s[0] >= a + MARGIN and s[1] <= b - MARGIN]
            part = [(s, min(b, s[1]) - max(a, s[0])) for s in lst if s not in full and min(b, s[1]) > max(a, s[0])]
            if full:
                P(f"     {net}: OK  strap {', '.join(f'{s[0]:.2f}..{s[1]:.2f}' for s in full)}")
            else:
                out['ok'] = False
                if part:
                    s, ov = part[0]
                    P(f"     {net}: LỖI strap {s[0]:.2f}..{s[1]:.2f} chỉ chồng {ov:.2f} µm lên đoạn (cần nằm trọn, cách mép >= {MARGIN} µm) -> rail hở")
                else:
                    P(f"     {net}: LỖI không có strap nào đi qua đoạn này -> rail hở")
    if not segs:
        P("[B] không có đoạn hàng bị cắt riêng (macro sát mép core)")

    # [C] hướng pin
    f = xform(orient, W, H)
    pts = [f(x, y) for x, y in pins]
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    dist = {'trái': cx, 'phải': w - cx, 'dưới': cy, 'trên': h - cy}
    side = min(dist, key=dist.get)
    room = {'trái': mx1 - core[0], 'phải': core[2] - mx2, 'dưới': my1 - core[1], 'trên': core[3] - my2}[side]
    other = {'trái': core[2] - mx2, 'phải': mx1 - core[0], 'dưới': core[3] - my2, 'trên': my1 - core[1]}
    biggest = max({'trái': mx1 - core[0], 'phải': core[2] - mx2, 'dưới': my1 - core[1], 'trên': core[3] - my2}.items(),
                  key=lambda kv: kv[1])
    msg = f"[C] pin ở mép {side}; trước mặt pin còn {room:.1f} µm tới mép core"
    if room < 2 * hh + 20:
        out['warn'].append('pin quay ra mép')
        msg += f"  -> CẢNH BÁO: pin quay ra mép, dây phải vòng qua macro (khoảng trống lớn nhất ở phía {biggest[0]}, {biggest[1]:.0f} µm)"
    elif biggest[0] != side:
        msg += f"  (khoảng trống lớn nhất ở phía {biggest[0]}, {biggest[1]:.0f} µm)"
    P(msg)

    # [D] nối nguồn cho SRAM
    cross = [s for s in vp if s[0] >= mx1 and s[1] <= mx2]
    if orient in ROTATED:
        P(f"[D] rail met2 của SRAM chạy DỌC -> strap met3 ngang riêng cho macro (như run lab)")
    else:
        msg = f"[D] rail met2 của SRAM chạy NGANG -> strap met4 core nối thẳng xuống; {len(cross)} cặp met4 đi qua macro"
        if len(cross) < 3:
            out['warn'].append('ít strap qua macro')
            msg += "  -> CẢNH BÁO: ít, nên giảm PDN_VPITCH"
        else:
            msg += " (kiểu nối này yếu hơn strap met3: ~820 so với ~1240 via ở các run trước)"
        P(msg)
    return out


def offset_ok_ranges(c, g, W, H, pins, orient, loc):
    """quét PDN_VOFFSET để tìm khoảng giá trị làm [B] đạt"""
    good = []
    pitch = g('PDN_VPITCH')
    for i in range(int(pitch * 10)):
        off = i / 10
        g2 = lambda k, off=off: off if k == 'PDN_VOFFSET' else g(k)
        if analyse(c, g2, W, H, pins, orient, loc)['ok']:
            good.append(off)
    rng = []
    for v in good:
        if rng and abs(v - rng[-1][1] - 0.1) < 1e-6:
            rng[-1][1] = v
        else:
            rng.append([v, v])
    return rng


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('config')
    ap.add_argument('--lef')
    ap.add_argument('--orient')
    ap.add_argument('--loc', nargs=2, type=float)
    ap.add_argument('--scan', action='store_true', help='quét 8 hướng x lưới vị trí, in các phương án đạt')
    ap.add_argument('--step', type=float, default=0.5)
    ap.add_argument('--margin', type=float, default=0.5)
    a = ap.parse_args()
    global MARGIN
    MARGIN = a.margin
    c, inst, place, lef, g = load_cfg(a.config)
    W, H, pins = read_lef(a.lef or lef)
    orient = a.orient or place['orientation']
    loc = a.loc or place['location']
    print(f"File: {a.config}   LEF: {a.lef or lef}  (SIZE {W} x {H}, {len(pins)} pin tín hiệu)")
    print(f"PDN: met4 rộng {g('PDN_VWIDTH')}, cách {g('PDN_VSPACING')}, bước {g('PDN_VPITCH')}, offset {g('PDN_VOFFSET')}; "
          f"halo {g('FP_MACRO_HORIZONTAL_HALO')}/{g('FP_MACRO_VERTICAL_HALO')}\n")
    if a.scan:
        core = core_box(c['DIE_AREA'], g)
        print(f"Quét x (bước {a.step} µm) cho 8 hướng, giữ y = {loc[1]:g} (hoặc y nhỏ nhất vừa core).")
        print("Cột 'x đạt lưới nguồn' = các khoảng x mà mọi đoạn hàng bị cắt đều có đủ strap VPWR và VGND.\n")
        print(f"{'hướng':6s} {'khung (µm)':16s} {'pin quay':9s} {'x đạt lưới nguồn':40s} ghi chú")
        for o in ODB:
            w, h = (H, W) if o in ROTATED else (W, H)
            y = min(max(loc[1], core[1]), core[3] - h)
            if y < core[1]:
                print(f"{o:6s} không vừa core theo chiều cao"); continue
            xs, x = [], core[0]
            while x + w <= core[2] + 1e-6:
                xs.append((round(x, 2), analyse(c, g, W, H, pins, o, (round(x, 2), y))))
                x += a.step
            rng = []
            for xv, r in xs:
                if r['ok']:
                    if rng and abs(xv - rng[-1][1] - a.step) < 1e-6: rng[-1][1] = xv
                    else: rng.append([xv, xv])
            r0 = xs[len(xs) // 2][1]
            side = re.search(r'pin ở mép ([^;\s]+)', '\n'.join(r0['lines'])).group(1)
            txt = ', '.join(f"{s_:g}..{e_:g}" if s_ != e_ else f"{s_:g}" for s_, e_ in rng) or 'không có'
            if len(txt) > 40: txt = txt[:37] + '...'
            need = 2 * g('FP_MACRO_HORIZONTAL_HALO') + 20
            if side == 'phải':   note = f"pin có >= {need:g} µm trước mặt khi x <= {core[2] - w - need:.1f}"
            elif side == 'trái': note = f"pin có >= {need:g} µm trước mặt khi x >= {core[0] + need:.1f}"
            elif side == 'dưới': note = f"trước pin {y - core[1]:.1f} µm" + ('' if y - core[1] >= need else ' -> quay ra mép')
            else:                note = f"trước pin {core[3] - y - h:.1f} µm" + ('' if core[3] - y - h >= need else ' -> quay ra mép')
            print(f"{o:6s} {w:6.2f}x{h:<8.2f} {side:9s} {txt:40s} {note}")
        return
    r = analyse(c, g, W, H, pins, orient, loc)
    print('\n'.join(r['lines']))
    print()
    if r['ok'] and not r['warn']:
        print('KẾT LUẬN: đạt, có thể chạy flow.')
    elif r['ok']:
        print('KẾT LUẬN: lưới nguồn đạt, nhưng có cảnh báo: ' + ', '.join(r['warn']))
    else:
        print('KẾT LUẬN: SẼ LỖI ở bước 21 (generatepdn). Gợi ý:')
        rng = offset_ok_ranges(c, g, W, H, pins, orient, loc)
        if rng:
            print('  - đổi PDN_VOFFSET sang một giá trị trong: ' + ', '.join(f'{s:g}..{e:g}' for s, e in rng[:6]))
        for dx in [d / 2 for d in range(1, 41)]:
            for sgn in (-1, 1):
                l2 = (round(loc[0] + sgn * dx, 2), loc[1])
                if analyse(c, g, W, H, pins, orient, l2)['ok']:
                    print(f'  - hoặc dời macro tới location {list(l2)} (lệch {sgn * dx:+g} µm theo x)')
                    break
            else:
                continue
            break


if __name__ == '__main__':
    main()
