#!/usr/bin/env python3
"""
只读提取 ZED ZONE 真实存档（test）地图路网与障碍物夹具，用于离线 2D 自动驾驶仿真回归测试。
严禁向存档目录写入或修改任何文件。
"""
import base64
import gzip
import json
import math
import os
import struct
import glob

DEFAULT_SAVE_DIR = os.environ.get("ZEDZONE_SAVE_DIR", "")
DEFAULT_RES_ASSETS = os.environ.get("ZEDZONE_RES_ASSETS", "")

CHUNK_SIZE = 96
ROAD_OFF_X = 816
ROAD_OFF_Y = 528

# ChunkTypes that hide main road in AutopilotStreetLayer.HidesMainRoad:
# bitmask 0x8000402 -> types 1, 10, 27, plus 38 (0x26)
HIDES_MAIN_ROAD_TYPES = {1, 10, 27, 38}
DRIVABLE_SURFACE_TILE_IDS = {1, 2, 3, 13, 200}

# Verified 1-based Vehicle1..15 collider dimensions from resources.assets (GameController.vehiclePrefabs)
VEHICLE_SPECS = [
    (4.40, 1.80),  # Vehicle1 (id=1, wreck idx=0)
    (4.40, 1.80),  # Vehicle2
    (4.00, 1.80),  # Vehicle3
    (4.00, 1.80),  # Vehicle4
    (5.70, 2.20),  # Vehicle5
    (5.40, 2.10),  # Vehicle6
    (4.40, 1.80),  # Vehicle7
    (4.00, 1.60),  # Vehicle8
    (4.00, 1.60),  # Vehicle9
    (4.80, 1.90),  # Vehicle10
    (5.00, 1.80),  # Vehicle11 (wreck idx=10)
    (3.75, 1.25),  # Vehicle12 Forklift
    (4.40, 2.00),  # Vehicle13 AutoCar
    (2.64, 1.43),  # Vehicle14 PetrolKart
    (2.64, 1.77),  # Vehicle15 ElectricKart
]

MILV1_FOOT_RECTS = {
    "B": (-1.3, 0.3, 2.6, 2.4),
    "F": (-1.1, 0.0, 2.2, 1.4),
    "J": (-1.0, 0.1, 2.0, 0.6),
    "L": (-1.4, 0.1, 2.8, 2.8),
    "M": (-1.4, 0.1, 2.8, 2.8),
    "R": (-0.6, 0.3, 0.7, 0.5),
    "W": (-1.5, 0.2, 3.0, 2.8),
}

BORNLZ_FOOT_RECTS = {
    "B": (-1.3, 0.3, 2.6, 2.4),
    "F": (-1.1, 0.0, 2.2, 1.4),
    "J": (-1.0, 0.1, 2.0, 0.6),
    "M": (-1.4, 0.1, 2.8, 2.8),
    "P": (-0.45, 0.1, 0.9, 0.8),
    "R": (-0.6, 0.3, 0.7, 0.5),
}

CPI2_LAMP_FOOT = (-0.45, 0.1, 0.9, 0.8)


def _round_half_even_f32(v: float) -> float:
    return float(round(v))


def build_carpark2_lamp_anchors(rx: int, ry: int, rw: int, rh: int):
    """Exact port of CarParkIsland2Layout.Build lamp placement (no map dependencies)."""
    w_f = float(rw)
    h_f = float(rh)
    if w_f < 6.0 or h_f < 7.5:
        return []

    best_score = -1e38
    best_top = -1
    best_bot = 0
    best_doubles = 0
    best_aisle = 0.0
    best_leftover = 0.0

    for r14 in (-1, 0):
        r12 = 1 if r14 == -1 else 0
        edi = r12
        while r14 + edi <= 1:
            ebx = 0
            esi = edi
            while ebx <= 8:
                if edi + ebx != 0:
                    bays_d = float(edi) * 5.0 + float(ebx) * 10.0
                    raw_aisle = (h_f - bays_d) / float(ebx + 1)
                    if raw_aisle >= 5.0:
                        aisle = min(8.0, float(_round_half_even_f32(raw_aisle * 2.0)) * 0.5)
                        if aisle >= 6.0:
                            leftover = h_f - bays_d - float(ebx + 1) * aisle
                            pen = 1.1 if (h_f >= 20.0 and aisle < 6.0) else 0.0
                            score = float(esi) - pen - abs(aisle - 7.0) * 0.05 - leftover * 0.02
                            if score > best_score + 0.0001:
                                best_score = score
                                best_top = r12
                                best_bot = r14 + edi
                                best_doubles = ebx
                                best_aisle = aisle
                                best_leftover = leftover
                ebx += 1
                esi += 2
            edi += 1

    if best_top < 0:
        return []

    kinds = []
    if best_top == 1:
        kinds.append(1)
    for _ in range(best_doubles):
        kinds.append(0)
    if best_bot == 1:
        kinds.append(2)

    y = float(max(ry, ry + rh)) - float(_round_half_even_f32(best_leftover)) * 0.5
    rows = []
    for i, kind in enumerate(kinds):
        if i > 0 or kind != 1:
            y -= best_aisle
        depth = 10.0 if kind == 0 else 5.0
        y0 = y - depth
        rows.append((kind, y0))
        y = y0

    # Segment packing along X
    best_seg_score = -1e38
    best_s = 0
    best_bays = 0
    for s in range(1, 9):
        end_m = 2.0 if s == 1 else 0.0
        bays = int(math.floor((w_f - float(s - 1) * 5.0 - 0.125 - end_m) / 2.5 + 0.0001))
        if bays < 2:
            continue
        if s > 1 and bays < 3 * s:
            continue
        sc = float(bays) - abs(float(bays) / float(s) - 3.0) * 0.8 + float(s - 1) * 1.2
        if sc > best_seg_score + 0.0001:
            best_seg_score = sc
            best_s = s
            best_bays = bays

    if best_s == 0:
        return []

    base_b = best_bays // best_s
    rem_b = best_bays % best_s
    rem_start = (best_s - rem_b) // 2
    seg_counts = [base_b + (1 if rem_start <= idx < rem_start + rem_b else 0) for idx in range(best_s)]

    span_x = float(best_s - 1) * 5.0 + float(best_bays) * 2.5 + 0.125
    x0_min = float(min(rx, rx + rw))
    x0_max = float(max(rx, rx + rw))
    cur_x = x0_min + float(_round_half_even_f32((w_f - span_x) * 2.0)) * 0.25
    first_seg_x0 = cur_x
    gap_xs = []
    for idx, cnt in enumerate(seg_counts):
        if idx == 0:
            first_seg_x0 = cur_x
        cur_x += float(cnt) * 2.5
        if idx < best_s - 1:
            gap_xs.append(cur_x + 2.5625)
            cur_x += 5.0

    end_lamps = (best_s == 1) and ((first_seg_x0 - x0_min) >= 0.95) and ((x0_max - (cur_x + 0.125)) > 0.95)
    left_end_x = (x0_min + first_seg_x0) * 0.5
    right_end_x = (x0_max + cur_x + 0.125) * 0.5

    anchors = []
    for kind, y0 in rows:
        ly = y0 + (4.5 if kind == 0 else (3.9 if kind == 1 else 0.2))
        for gx in gap_xs:
            anchors.append((gx, ly))
        if end_lamps:
            anchors.append((left_end_x, ly))
            anchors.append((right_end_x, ly))
    return anchors


def is_lot_asphalt_surface(rx: float, ry: float, rw: float, rh: float, tile1_set) -> bool:
    min_x = int(math.floor(rx + 0.01))
    max_x = int(math.ceil(rx + rw - 0.01))
    min_y = int(math.floor(ry + 0.01))
    max_y = int(math.ceil(ry + rh - 0.01))
    total = 0
    hits = 0
    for ix in range(min_x, max_x):
        for iy in range(min_y, max_y):
            total += 1
            if (ix, iy) in tile1_set:
                hits += 1
    return total > 0 and (hits / float(total)) >= 1.0 - 1e-5


def read_varint(buf: bytes, i: int):
    shift = 0
    val = 0
    while True:
        b = buf[i]
        i += 1
        val |= (b & 0x7F) << shift
        if not (b & 0x80):
            return val, i
        shift += 7


def decode_proto(buf: bytes):
    i = 0
    fields = {}
    n = len(buf)
    while i < n:
        key, i = read_varint(buf, i)
        fn = key >> 3
        wt = key & 7
        if wt == 0:
            v, i = read_varint(buf, i)
        elif wt == 1:
            v = struct.unpack_from("<d", buf, i)[0]
            i += 8
        elif wt == 2:
            ln, i = read_varint(buf, i)
            v = buf[i : i + ln]
            i += ln
        elif wt == 5:
            v = struct.unpack_from("<f", buf, i)[0]
            i += 4
        else:
            raise ValueError(f"Unsupported protobuf wire type {wt} at offset {i}")
        fields.setdefault(fn, []).append((wt, v))
    return fields


def to_s32(v: int) -> int:
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v >= (1 << 31) else v


def to_s64(v: int) -> int:
    return v - (1 << 64) if v >= (1 << 63) else v


def read_unity_str(buf: bytes, o: int):
    ln = struct.unpack_from("<i", buf, o)[0]
    s = buf[o + 4 : o + 4 + ln].decode("utf-8", "replace")
    return s, o + 4 + ((ln + 3) & ~3)


def extract_terrain_attrs(res_assets_path: str):
    with open(res_assets_path, "rb") as f:
        data = f.read()
    data_off = struct.unpack_from(">Q", data, 32)[0]
    pos = data.index(b"\x00", 48) + 1 + 5
    tc = struct.unpack_from("<i", data, pos)[0]
    pos += 4
    types = []
    for _ in range(tc):
        cid = struct.unpack_from("<i", data, pos)[0]
        pos += 7 + (16 if cid == 114 else 0) + 16
        types.append(cid)
    oc = struct.unpack_from("<i", data, pos)[0]
    pos += 4

    attrs = {}
    for _ in range(oc):
        pos = (pos + 3) & ~3
        pos += 8  # path_id
        bs = struct.unpack_from("<Q", data, pos)[0]
        pos += 8
        bz = struct.unpack_from("<I", data, pos)[0]
        pos += 4
        tid = struct.unpack_from("<i", data, pos)[0]
        pos += 4
        if types[tid] != 114 or bz < 40:
            continue
        off = data_off + bs
        if struct.unpack_from("<q", data, off + 4)[0] != 0:
            continue
        sfid, spid = struct.unpack_from("<iq", data, off + 16)
        if (sfid, spid) != (1, 2918):
            continue
        ln = struct.unpack_from("<i", data, off + 28)[0]
        boff = off + 32 + ((ln + 3) & ~3)
        body = data[boff : off + bz]
        if len(body) < 80:
            continue

        idv = struct.unpack_from("<i", body, 0)[0]
        cn, o = read_unity_str(body, 4)
        en, o = read_unity_str(body, o)
        _, o = read_unity_str(body, o)  # chineseDescription
        spr, o = read_unity_str(body, o)
        scnt, hp = struct.unpack_from("<if", body, o)
        o += 8 + 16  # spriteCount, defaultHP, 4 floats color
        col_x, col_y, _, _ = struct.unpack_from("<ffff", body, o)
        o += 16
        flags = [struct.unpack_from("<i", body, o + 4 * k)[0] for k in range(9)]
        has_collision = flags[4] != 0
        o += 36
        ac = struct.unpack_from("<i", body, o)[0]
        o += 4
        after = o + ac * 4
        destructible = False
        if after + 4 <= len(body):
            destructible = struct.unpack_from("<i", body, after)[0] != 0

        flimsy = bool(
            has_collision
            and destructible
            and hp <= 600.0
            and max(col_x, col_y) <= 2.0 + 1e-4
        )
        attrs[idv] = {
            "id": idv,
            "cn": cn,
            "en": en,
            "sprite": spr,
            "hp": float(hp),
            "colX": round(float(col_x), 3),
            "colY": round(float(col_y), 3),
            "hasCollision": has_collision,
            "destructible": destructible,
            "flimsy": flimsy,
        }
    return attrs


def parse_road_bin(road_bin_path: str):
    with gzip.open(road_bin_path, "rb") as f:
        raw = f.read()
    magic, ver, lver, xlen, ylen, edges, ehash = struct.unpack_from("<4siiiiii", raw, 0)
    if magic != b"10DR":
        raise ValueError(f"Unexpected road.bin magic {magic!r}")
    grid_len = xlen * ylen
    tiles = raw[28 : 28 + grid_len]

    # Parse tail road centerlines: int32 listCount, then each list has int32 count + pairs of (int32 ix, int32 iy)
    off = 28 + grid_len
    centerlines = []
    if off + 4 <= len(raw):
        list_count = struct.unpack_from("<i", raw, off)[0]
        off += 4
        for _ in range(list_count):
            if off + 4 > len(raw):
                break
            cnt = struct.unpack_from("<i", raw, off)[0]
            off += 4
            pts = []
            for _ in range(cnt):
                if off + 8 > len(raw):
                    break
                ix, iy = struct.unpack_from("<ii", raw, off)
                off += 8
                pts.append([round(ix - ROAD_OFF_X + 0.5, 2), round(iy - ROAD_OFF_Y + 0.5, 2)])
            if len(pts) >= 2:
                # Decimate long centerlines every 4 points for light JSON
                dec = pts[::4]
                if dec[-1] != pts[-1]:
                    dec.append(pts[-1])
                centerlines.append(dec)
    return xlen, ylen, tiles, centerlines


def unpack_surface_tiles(b51: bytes):
    i = 0
    w, i = read_varint(b51, i)
    h, i = read_varint(b51, i)
    min_x, i = read_varint(b51, i)
    min_y, i = read_varint(b51, i)
    min_x = to_s64(min_x)
    min_y = to_s64(min_y)
    payload = b51[i:]
    if len(payload) != w * h or w <= 0 or h <= 0:
        return None
    return w, h, int(min_x), int(min_y), payload


def merge_grid_cells_to_rects(cells_set):
    """Merge 1x1m integer (x, y) world cells into horizontal strips for compact obstacle storage."""
    by_y = {}
    for x, y in cells_set:
        by_y.setdefault(y, []).append(x)
    rects = []
    for y, xs in by_y.items():
        xs.sort()
        start = prev = xs[0]
        for x in xs[1:]:
            if x == prev + 1:
                prev = x
            else:
                w = prev - start + 1
                rects.append((start + w * 0.5, y + 0.5, float(w), 1.0))
                start = prev = x
        w = prev - start + 1
        rects.append((start + w * 0.5, y + 0.5, float(w), 1.0))
    return rects


def main():
    out_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    fixtures_dir = os.path.join(out_dir, "fixtures")
    svg_dir = os.path.join(out_dir, "out")
    os.makedirs(fixtures_dir, exist_ok=True)
    os.makedirs(svg_dir, exist_ok=True)

    attrs = extract_terrain_attrs(DEFAULT_RES_ASSETS)
    with open(os.path.join(fixtures_dir, "terrain_attrs.json"), "w", encoding="utf-8") as f:
        json.dump(attrs, f, ensure_ascii=False, indent=2)
    print(f"Extracted {len(attrs)} TerrainObjectAttr entries -> terrain_attrs.json")

    xlen, ylen, road_tiles, centerlines = parse_road_bin(
        os.path.join(DEFAULT_SAVE_DIR, "RoadCache", "road.bin")
    )

    chunk_files = sorted(glob.glob(os.path.join(DEFAULT_SAVE_DIR, "Chunks", "*.chunk")))
    parsed_chunks = []
    min_cx, max_cx = 999, -999
    min_cy, max_cy = 999, -999
    for cp in chunk_files:
        with open(cp, "rb") as f:
            cb = f.read()
        if cb[:2] == b"\x1f\x8b":
            cb = gzip.decompress(cb)
        ct = decode_proto(cb)
        cx = to_s32(ct[1][0][1]) if 1 in ct else 0
        cy = to_s32(ct[2][0][1]) if 2 in ct else 0
        min_cx, max_cx = min(min_cx, cx), max(max_cx, cx)
        min_cy, max_cy = min(min_cy, cy), max(max_cy, cy)
        parsed_chunks.append((cx, cy, ct))

    # Use full road.bin world bounds so both all explored chunks and unexplored frontier roads are included
    world_ox = -ROAD_OFF_X
    world_oy = -ROAD_OFF_Y
    world_w = xlen
    world_h = ylen
    print(f"Explored chunks ({len(parsed_chunks)}): cx=[{min_cx}..{max_cx}], cy=[{min_cy}..{max_cy}] -> full road world [{world_ox},{world_ox+world_w}) x [{world_oy},{world_oy+world_h})")

    # Slice roadTileID (column-major byte[xLength, yLength] -> ix * ylen + iy) into row-major world slice
    road_slice = bytearray(world_w * world_h)
    street_slice = bytearray(world_w * world_h)
    for ly in range(world_h):
        wy = world_oy + ly
        iy = wy + ROAD_OFF_Y
        if not (0 <= iy < ylen):
            continue
        dst_row = ly * world_w
        for lx in range(world_w):
            wx = world_ox + lx
            ix = wx + ROAD_OFF_X
            if 0 <= ix < xlen:
                road_slice[dst_row + lx] = road_tiles[ix * ylen + iy]

    chunks_meta = []
    obstacles = []  # {x, y, w, h, angleDeg, kind, attrId, hard}

    def add_terrain_obj(t, origin_wx: float, origin_wy: float, from_building: bool = False):
        oid = t[1][0][1] if 1 in t else 0
        attr = attrs.get(oid)
        if not attr or not attr["hasCollision"]:
            return
        w0, h0 = attr["colX"], attr["colY"]
        if w0 <= 0.01 or h0 <= 0.01:
            return
        hp = t[3][0][1] if 3 in t else attr["hp"]
        if hp <= 0.0:
            return
        direction = to_s32(t[4][0][1]) if 4 in t else 0
        sprite_idx = to_s32(t[2][0][1]) if 2 in t else 0
        lx = float(t[20][0][1]) if 20 in t else 0.0
        ly = float(t[21][0][1]) if 21 in t else 0.0
        wx = origin_wx + lx
        wy = origin_wy + ly

        angle_deg = 0.0
        w, h = w0, h0
        if oid == 228:
            # VehicleWreckage.LoadFurnitureSprite: 16 angle steps (-22.5 deg/step), size=(vx-1, vy-0.2)
            v_idx = max(0, min(10, sprite_idx // 16))
            a_idx = sprite_idx % 16
            vw, vh = VEHICLE_SPECS[v_idx]
            w = max(0.5, vw - 1.0)
            h = max(0.5, vh - 0.2)
            angle_deg = -22.5 * a_idx
        elif oid == 410:
            # 32-direction RoadFence: 0 is +X horizontal, steps are -11.25 deg
            angle_deg = -(direction % 32) * 11.25
        elif direction in (2, 3):
            w, h = h0, w0

        if oid in (1, 90):
            kind = "tree"
        elif oid in (24, 400, 401, 402, 410, 604, 605):
            kind = "fence"
        elif oid == 228:
            kind = "wreck"
        elif from_building:
            kind = "bprop"
        else:
            kind = "prop"

        obstacles.append(
            {
                "x": round(wx, 2),
                "y": round(wy, 2),
                "w": round(w, 2),
                "h": round(h, 2),
                "angleDeg": round(angle_deg, 2),
                "kind": kind,
                "attrId": oid,
                "hard": not attr["flimsy"],
            }
        )

    bld_tile_overlap_road = 0
    for cx, cy, ct in parsed_chunks:
        ctype = ct[3][0][1] if 3 in ct else 0
        hides_main = ctype in HIDES_MAIN_ROAD_TYPES
        chunks_meta.append({"cx": cx, "cy": cy, "chunkType": ctype, "hidesMainRoad": hides_main})
        cwx = cx * CHUNK_SIZE
        cwy = cy * CHUNK_SIZE

        # Match AutopilotStreetLayer.HidesMainRoad: suppress main diagonal road inside town/facility chunks
        if hides_main:
            for ly in range(-48, 48):
                sy = (cwy + ly) - world_oy
                if not (0 <= sy < world_h):
                    continue
                srow = sy * world_w
                for lx in range(-48, 48):
                    sx = (cwx + lx) - world_ox
                    if 0 <= sx < world_w:
                        road_slice[srow + sx] = 0

        # 1) TerrainObjectList (field 10)
        for _, raw_tod in ct.get(10, []):
            add_terrain_obj(decode_proto(raw_tod), cwx, cwy, False)

        # 2) Drivable surface tiles -> street_slice (field 51 column-major px*ph+py or field 11 surfaceTileDataList)
        tile1_local = set()
        if 51 in ct:
            unpacked = unpack_surface_tiles(ct[51][0][1])
            if unpacked:
                pw, ph, pmin_x, pmin_y, payload = unpacked
                for px in range(pw):
                    lx = pmin_x + px
                    wx = cwx + lx
                    sx = wx - world_ox
                    pcol = px * ph
                    for py in range(ph):
                        v = payload[pcol + py]
                        if v == 0:
                            continue
                        tile_id = v - 1
                        ly = pmin_y + py
                        if tile_id == 1:
                            tile1_local.add((lx, ly))
                        if tile_id in DRIVABLE_SURFACE_TILE_IDS and 0 <= sx < world_w:
                            wy = cwy + ly
                            sy = wy - world_oy
                            if 0 <= sy < world_h:
                                street_slice[sy * world_w + sx] = 1
        elif 11 in ct:
            for _, raw_st in ct[11]:
                st = decode_proto(raw_st)
                tid = st[3][0][1] if 3 in st else -1
                lx = to_s32(st[1][0][1]) if 1 in st else 0
                ly = to_s32(st[2][0][1]) if 2 in st else 0
                if tid == 1:
                    tile1_local.add((lx, ly))
                if tid in DRIVABLE_SURFACE_TILE_IDS:
                    sx = (cwx + lx) - world_ox
                    sy = (cwy + ly) - world_oy
                    if 0 <= sx < world_w and 0 <= sy < world_h:
                        street_slice[sy * world_w + sx] = 1

        # 3) BuildingData (field 13): extract exact solid wall (s37/s32/s33) & interior floor (s36) cells
        bld_cells = set()
        for _, raw_b in ct.get(13, []):
            bd = decode_proto(raw_b)
            bx = to_s32(bd[1][0][1]) if 1 in bd else 0
            by = to_s32(bd[2][0][1]) if 2 in bd else 0
            if 20 in bd:
                # Inspect ground floor (first entry) wall/floor tiles
                f20 = decode_proto(bd[20][0][1])
                for sk in (32, 33, 36, 37):
                    for _, raw_t in f20.get(sk, []):
                        td = decode_proto(raw_t)
                        tx = to_s32(td[1][0][1]) if 1 in td else 0
                        ty = to_s32(td[2][0][1]) if 2 in td else 0
                        wx = cwx + bx + tx
                        wy = cwy + by + ty
                        bld_cells.add((wx, wy))
            # Outside terrain objects around buildings (local coords relative to building corner!)
            for _, raw_ot in bd.get(10, []):
                add_terrain_obj(decode_proto(raw_ot), cwx + bx, cwy + by, True)

        for rx, ry, rw, rh in merge_grid_cells_to_rects(bld_cells):
            # Track how many merged building strips touch main road pixels (sanity check)
            obstacles.append(
                {
                    "x": round(rx, 2),
                    "y": round(ry, 2),
                    "w": round(rw, 2),
                    "h": round(rh, 2),
                    "angleDeg": 0.0,
                    "kind": "building",
                    "attrId": -1,
                    "hard": True,
                }
            )
        for wx, wy in bld_cells:
            sx, sy = wx - world_ox, wy - world_oy
            if 0 <= sx < world_w and 0 <= sy < world_h and road_slice[sy * world_w + sx] > 0:
                bld_tile_overlap_road += 1

        # 4) Parked vehicles (field 17): vehicleId=f1, worldX=f10, worldY=f11, eulerAngleZ=f15
        for _, raw_v in ct.get(17, []):
            vd = decode_proto(raw_v)
            vid = vd[1][0][1] if 1 in vd else 1
            vx = float(vd[10][0][1]) if 10 in vd else 0.0
            vy = float(vd[11][0][1]) if 11 in vd else 0.0
            ang = float(vd[15][0][1]) if 15 in vd else 0.0
            vw, vh = VEHICLE_SPECS[vid - 1] if 1 <= vid <= len(VEHICLE_SPECS) else (4.4, 2.0)
            obstacles.append(
                {
                    "x": round(vx, 2),
                    "y": round(vy, 2),
                    "w": round(vw, 2),
                    "h": round(vh, 2),
                    "angleDeg": round(ang, 2),
                    "kind": "vehicle",
                    "attrId": vid,
                    "hard": True,
                }
            )

        # 5) Chunk propertyPairs (field 40): milV1 / bornLZ / cpI2 runtime solid boxes
        def append_solid_rect(lx: float, ly: float, rect, attr_tag: int):
            rx, ry, rw, rh = rect
            obstacles.append(
                {
                    "x": round(cwx + lx + rx + rw * 0.5, 2),
                    "y": round(cwy + ly + ry + rh * 0.5, 2),
                    "w": round(rw, 2),
                    "h": round(rh, 2),
                    "angleDeg": 0.0,
                    "kind": "prop",
                    "attrId": attr_tag,
                    "hard": True,
                }
            )

        seen_prop_keys = set()
        for _, raw_pp in ct.get(40, []):
            pp = decode_proto(raw_pp)
            if 1 not in pp or 2 not in pp:
                continue
            pkey = pp[1][0][1].decode("utf-8", "replace")
            if pkey not in ("milV1", "bornLZ", "cpI2") or pkey in seen_prop_keys:
                continue
            seen_prop_keys.add(pkey)
            pval = pp[2][0][1].decode("utf-8", "replace")
            if pkey == "milV1":
                for seg in pval.split(";"):
                    seg = seg.strip()
                    if not seg:
                        continue
                    parts = seg.split(",")
                    tag = parts[0]
                    if tag in MILV1_FOOT_RECTS and len(parts) >= 3:
                        try:
                            lx = float(parts[1])
                            ly = float(parts[2])
                            append_solid_rect(lx, ly, MILV1_FOOT_RECTS[tag], -10)
                        except ValueError:
                            pass
                    elif tag == "P" and len(parts) >= 5:
                        try:
                            prx, pry, prw, prh = int(parts[1]), int(parts[2]), int(parts[3]), int(parts[4])
                            for ax, ay in build_carpark2_lamp_anchors(prx, pry, prw, prh):
                                if is_lot_asphalt_surface(ax + CPI2_LAMP_FOOT[0], ay + CPI2_LAMP_FOOT[1], CPI2_LAMP_FOOT[2], CPI2_LAMP_FOOT[3], tile1_local):
                                    append_solid_rect(ax, ay, CPI2_LAMP_FOOT, -11)
                        except ValueError:
                            pass
            elif pkey == "bornLZ":
                for seg in pval.split(";"):
                    seg = seg.strip()
                    if not seg:
                        continue
                    parts = seg.split(",")
                    tag = parts[0]
                    if tag in BORNLZ_FOOT_RECTS and len(parts) >= 3:
                        try:
                            lx = float(parts[1])
                            ly = float(parts[2])
                            append_solid_rect(lx, ly, BORNLZ_FOOT_RECTS[tag], -12)
                        except ValueError:
                            pass
            elif pkey == "cpI2":
                for seg in pval.split(";"):
                    seg = seg.strip()
                    if not seg:
                        continue
                    parts = seg.split(",")
                    if len(parts) >= 4:
                        try:
                            prx, pry, prw, prh = int(parts[0]), int(parts[1]), int(parts[2]), int(parts[3])
                            for ax, ay in build_carpark2_lamp_anchors(prx, pry, prw, prh):
                                if is_lot_asphalt_surface(ax + CPI2_LAMP_FOOT[0], ay + CPI2_LAMP_FOOT[1], CPI2_LAMP_FOOT[2], CPI2_LAMP_FOOT[3], tile1_local):
                                    append_solid_rect(ax, ay, CPI2_LAMP_FOOT, -13)
                        except ValueError:
                            pass

    # Filter centerlines within explored bounds
    bounded_cl = []
    for cl in centerlines:
        if any(world_ox <= p[0] < world_ox + world_w and world_oy <= p[1] < world_oy + world_h for p in cl):
            bounded_cl.append(cl)

    world_data = {
        "mapId": os.path.basename(os.path.normpath(DEFAULT_SAVE_DIR)) or "custom_map",
        "worldOriginX": world_ox,
        "worldOriginY": world_oy,
        "width": world_w,
        "height": world_h,
        "chunkSize": CHUNK_SIZE,
        "chunks": chunks_meta,
        "roadTierBase64": base64.b64encode(bytes(road_slice)).decode("ascii"),
        "streetMaskBase64": base64.b64encode(bytes(street_slice)).decode("ascii"),
        "centerlines": bounded_cl,
        "obstacles": obstacles,
    }
    world_gz = os.path.join(fixtures_dir, "test_world.json.gz")
    with gzip.open(world_gz, "wt", encoding="utf-8") as f:
        json.dump(world_data, f, separators=(",", ":"))

    hard_cnt = sum(1 for o in obstacles if o["hard"])
    flimsy_cnt = sum(1 for o in obstacles if not o["hard"])
    street_cnt = sum(1 for b in street_slice if b > 0)
    road_cnt = sum(1 for b in road_slice if b > 0)
    print(
        f"Saved test_world.json.gz ({os.path.getsize(world_gz)//1024} KB): "
        f"roadTiles={road_cnt}, streetTiles={street_cnt}, obstacles={len(obstacles)} (hard={hard_cnt}, flimsy={flimsy_cnt}), "
        f"actualBldTilesOnRoad={bld_tile_overlap_road}"
    )

    # Render overview SVG and zoom SVG (240x240m around (-192..96, -144..144) covering -1_-1, 0_0, -1_0)
    render_svg(
        os.path.join(svg_dir, "test_world_overview.svg"),
        world_ox,
        world_oy,
        world_w,
        world_h,
        world_ox,
        world_oy,
        world_w,
        world_h,
        road_slice,
        street_slice,
        chunks_meta,
        obstacles,
        step=2,
        px_per_m=1.2,
    )
    render_svg(
        os.path.join(svg_dir, "test_world_town_zoom.svg"),
        world_ox,
        world_oy,
        world_w,
        world_h,
        -160,
        -160,
        240,
        240,
        road_slice,
        street_slice,
        chunks_meta,
        obstacles,
        step=1,
        px_per_m=4.0,
    )


def render_svg(
    path,
    wox,
    woy,
    ww,
    wh,
    vx0,
    vy0,
    vw,
    vh,
    road_slice,
    street_slice,
    chunks_meta,
    obstacles,
    step=2,
    px_per_m=2.0,
):
    svg_w = int(vw * px_per_m)
    svg_h = int(vh * px_per_m)
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{svg_w}" height="{svg_h}" viewBox="0 0 {vw} {vh}">',
        f'<rect width="{vw}" height="{vh}" fill="#141416"/>',
        # Flip Y so +Y is up like Unity world space
        f'<g transform="translate({-vx0},{vy0 + vh}) scale(1,-1)">',
    ]

    # Explored chunk outlines
    for c in chunks_meta:
        cx0 = c["cx"] * CHUNK_SIZE - 48
        cy0 = c["cy"] * CHUNK_SIZE - 48
        if cx0 + CHUNK_SIZE < vx0 or cx0 > vx0 + vw or cy0 + CHUNK_SIZE < vy0 or cy0 > vy0 + vh:
            continue
        lines.append(
            f'<rect x="{cx0}" y="{cy0}" width="{CHUNK_SIZE}" height="{CHUNK_SIZE}" fill="#1a1d22" stroke="#2b3038" stroke-width="0.6"/>'
        )

    # Paved street tiles
    for wy in range(max(woy, vy0), min(woy + wh, vy0 + vh), step):
        sy = wy - woy
        row = sy * ww
        wx_start = max(wox, vx0)
        wx_end = min(wox + ww, vx0 + vw)
        run_s = None
        for wx in range(wx_start, wx_end, step):
            sx = wx - wox
            if street_slice[row + sx] > 0 and road_slice[row + sx] == 0:
                if run_s is None:
                    run_s = wx
            else:
                if run_s is not None:
                    lines.append(
                        f'<rect x="{run_s}" y="{wy}" width="{wx - run_s}" height="{step}" fill="#2a2f3a"/>'
                    )
                    run_s = None
        if run_s is not None:
            lines.append(
                f'<rect x="{run_s}" y="{wy}" width="{wx_end - run_s}" height="{step}" fill="#2a2f3a"/>'
            )

    # Roads by tier
    tier_colors = {1: "#5e4b3c", 2: "#4d5666", 3: "#758299"}
    for wy in range(max(woy, vy0), min(woy + wh, vy0 + vh), step):
        sy = wy - woy
        row = sy * ww
        wx_start = max(wox, vx0)
        wx_end = min(wox + ww, vx0 + vw)
        cur_t = 0
        run_s = None
        for wx in range(wx_start, wx_end, step):
            sx = wx - wox
            t = road_slice[row + sx]
            if t != cur_t:
                if cur_t > 0:
                    lines.append(
                        f'<rect x="{run_s}" y="{wy}" width="{wx - run_s}" height="{step}" fill="{tier_colors.get(cur_t, "#555")}"/>'
                    )
                cur_t = t
                run_s = wx if t > 0 else None
        if cur_t > 0 and run_s is not None:
            lines.append(
                f'<rect x="{run_s}" y="{wy}" width="{wx_end - run_s}" height="{step}" fill="{tier_colors.get(cur_t, "#555")}"/>'
            )

    # Obstacles
    kind_colors = {
        "building": "#a85448",
        "fence": "#e69f45",
        "tree": "#3c8a56",
        "vehicle": "#4ba3e3",
        "wreck": "#9d6bd8",
        "prop": "#c95f6b",
        "bprop": "#8a6d62",
    }
    for ob in obstacles:
        ox, oy, ow, oh = ob["x"], ob["y"], ob["w"], ob["h"]
        mr = max(ow, oh)
        if ox + mr < vx0 or ox - mr > vx0 + vw or oy + mr < vy0 or oy - mr > vy0 + vh:
            continue
        col = kind_colors.get(ob["kind"], "#888")
        if abs(ob["angleDeg"]) > 0.1:
            lines.append(
                f'<rect x="{-ow*0.5:.2f}" y="{-oh*0.5:.2f}" width="{ow:.2f}" height="{oh:.2f}" fill="{col}" fill-opacity="0.88" transform="translate({ox:.2f},{oy:.2f}) rotate({ob["angleDeg"]:.1f})"/>'
            )
        else:
            lines.append(
                f'<rect x="{ox-ow*0.5:.2f}" y="{oy-oh*0.5:.2f}" width="{ow:.2f}" height="{oh:.2f}" fill="{col}" fill-opacity="0.88"/>'
            )

    lines.append("</g></svg>")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"Rendered SVG -> {path}")


if __name__ == "__main__":
    main()
