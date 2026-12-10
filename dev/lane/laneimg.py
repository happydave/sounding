"""Image work for Sounding's visual-test lane (WI 2991): pixel hashes, difference counts, the flat
frame check and the labelled sheet. Pillow only."""
import hashlib

from PIL import Image, ImageChops, ImageDraw, ImageFont

CELL_W, CELL_H, PAD, HEAD, ROWHEAD = 480, 270, 8, 44, 46
GAIN = 8


def rgb(path):
    return Image.open(path).convert("RGB")


def pixel_hash(path):
    """SHA-256 of the decoded RGB8 pixels, prefixed with the size."""
    im = rgb(path)
    h = hashlib.sha256(f"{im.size[0]}x{im.size[1]}:".encode())
    h.update(im.tobytes())
    return h.hexdigest(), list(im.size)


def png_sha256(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def is_flat(path):
    """True when every pixel has the same colour."""
    return all(lo == hi for lo, hi in rgb(path).getextrema())


def diff_stats(path_a, path_b):
    """Pixels whose largest channel difference is above 0 and above 16, and the largest."""
    a, b = rgb(path_a), rgb(path_b)
    if a.size != b.size:
        return {"size_mismatch": [list(a.size), list(b.size)]}
    d = ImageChops.difference(a, b)
    r, g, bl = d.split()
    m = ImageChops.lighter(r, ImageChops.lighter(g, bl))
    hist = m.histogram()
    return {
        "n_gt0": sum(hist[1:]),
        "n_gt16": sum(hist[17:]),
        "max": max((i for i, c in enumerate(hist) if c), default=0),
    }


def changed_regions(path_a, path_b, cell=8, pad=8):
    """Boxes `[x0, y0, x1, y1]` (x1, y1 exclusive) around each 8-connected group of `cell`-sized
    cells holding a pixel whose largest channel difference is above 0, padded by `pad` and clipped
    to the frame, sorted by (y0, x0). `[]` for identical frames, None when the sizes differ."""
    a, b = rgb(path_a), rgb(path_b)
    if a.size != b.size:
        return None
    r, g, bl = ImageChops.difference(a, b).split()
    mask = ImageChops.lighter(r, ImageChops.lighter(g, bl))
    w, h = mask.size
    cells = set()
    for cy in range(0, h, cell):
        for cx in range(0, w, cell):
            if mask.crop((cx, cy, min(cx + cell, w), min(cy + cell, h))).getbbox():
                cells.add((cx // cell, cy // cell))
    seen, boxes = set(), []
    for start in sorted(cells):
        if start in seen:
            continue
        seen.add(start)
        stack, group = [start], []
        while stack:
            x, y = stack.pop()
            group.append((x, y))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    q = (x + dx, y + dy)
                    if q in cells and q not in seen:
                        seen.add(q)
                        stack.append(q)
        xs, ys = [x for x, _ in group], [y for _, y in group]
        boxes.append([max(0, min(xs) * cell - pad), max(0, min(ys) * cell - pad),
                      min(w, (max(xs) + 1) * cell + pad), min(h, (max(ys) + 1) * cell + pad)])
    return sorted(boxes, key=lambda bx: (bx[1], bx[0]))


def _fonts():
    try:
        return (ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 15),
                ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 20))
    except OSError:
        f = ImageFont.load_default()
        return f, f


def sheet(rows, out, title, columns=("golden", "new", f"|golden - new| x {GAIN}")):
    """A labelled sheet. Each row is `(label, [cell, cell, cell])`; a cell is an image path, a
    `("diff", a, b)` tuple, or None (drawn as a labelled grey box)."""
    font, big = _fonts()
    width = PAD + len(columns) * (CELL_W + PAD)
    height = HEAD + 30 + max(1, len(rows)) * (ROWHEAD + CELL_H + PAD)
    img = Image.new("RGB", (width, height), "white")
    dr = ImageDraw.Draw(img)
    dr.text((PAD, 8), title, fill="black", font=big)
    for i, c in enumerate(columns):
        dr.text((PAD + i * (CELL_W + PAD), HEAD + 6), f"column: {c}", fill="black", font=font)
    for r, (label, cells) in enumerate(rows):
        y = HEAD + 30 + r * (ROWHEAD + CELL_H + PAD)
        for k, line in enumerate(label.split("\n")[:2]):
            dr.text((PAD, y + 2 + k * 20), ("row: " if k == 0 else "     ") + line, fill="black", font=font)
        for i, cell in enumerate(cells):
            x = PAD + i * (CELL_W + PAD)
            im = None
            if isinstance(cell, tuple) and cell[0] == "diff":
                a, b = rgb(cell[1]), rgb(cell[2])
                if a.size == b.size:
                    im = ImageChops.difference(a, b).point(lambda v: min(255, v * GAIN))
            elif cell:
                im = rgb(cell)
            if im is None:
                dr.rectangle([x, y + ROWHEAD, x + CELL_W, y + ROWHEAD + CELL_H], fill="#bbbbbb")
                dr.text((x + 10, y + ROWHEAD + 10), "none", fill="black", font=font)
            else:
                img.paste(im.resize((CELL_W, CELL_H)), (x, y + ROWHEAD))
    img.save(out, quality=88)
    return img.size


TILE_W, TILE_H, TILE_HEAD, MAX_TILES, MAX_ZOOM = 356, 200, 18, 24, 8


def _cell(cell):
    if isinstance(cell, tuple) and cell[0] == "diff":
        a, b = rgb(cell[1]), rgb(cell[2])
        return ImageChops.difference(a, b).point(lambda v: min(255, v * GAIN)) if a.size == b.size else None
    return rgb(cell) if cell else None


def _zoom(box, room_w, room_h):
    """The enlargement for a crop: the largest integer from 1 to MAX_ZOOM that fits, or the
    fraction that shrinks it to fit."""
    w, h = box[2] - box[0], box[3] - box[1]
    k = min(MAX_ZOOM, room_w // w, room_h // h)
    return k if k >= 1 else min(room_w / w, room_h / h)


def against_sheet(rows, out, title, columns):
    """`sheet`'s rows, each followed by enlarged crops of its regions, a's beside b's. A row is
    `(label, cells, crops)`, crops None or `(path_a, path_b, boxes)`. Returns the tiles drawn per
    row, at most MAX_TILES."""
    font, big = _fonts()
    width = PAD + len(columns) * (CELL_W + PAD)
    per_line = max(1, (width - PAD) // (TILE_W + PAD))
    heights = []
    for _, _, crops in rows:
        n = min(MAX_TILES, len(crops[2])) if crops else 0
        strip = (22 + -(-n // per_line) * (TILE_H + PAD)) if n else 0
        heights.append(ROWHEAD + CELL_H + PAD + strip)
    img = Image.new("RGB", (width, HEAD + 30 + max(sum(heights), CELL_H)), "white")
    dr = ImageDraw.Draw(img)
    dr.text((PAD, 8), title, fill="black", font=big)
    for i, c in enumerate(columns):
        dr.text((PAD + i * (CELL_W + PAD), HEAD + 6), f"column: {c}", fill="black", font=font)
    drawn, y = [], HEAD + 30
    for (label, cells, crops), height in zip(rows, heights):
        for k, line in enumerate(label.split("\n")[:2]):
            dr.text((PAD, y + 2 + k * 20), ("row: " if k == 0 else "     ") + line, fill="black", font=font)
        for i, cell in enumerate(cells):
            x = PAD + i * (CELL_W + PAD)
            im = _cell(cell)
            if im is None:
                dr.rectangle([x, y + ROWHEAD, x + CELL_W, y + ROWHEAD + CELL_H], fill="#bbbbbb")
                dr.text((x + 10, y + ROWHEAD + 10), "none", fill="black", font=font)
            else:
                img.paste(im.resize((CELL_W, CELL_H)), (x, y + ROWHEAD))
        n = 0
        if crops:
            a, b, boxes = rgb(crops[0]), rgb(crops[1]), crops[2]
            n = min(MAX_TILES, len(boxes))
            sy = y + ROWHEAD + CELL_H + PAD
            more = f"; the first {n} shown, all {len(boxes)} in the JSON" if len(boxes) > n else ""
            dr.text((PAD, sy + 2), f"crops of the {len(boxes)} changed region(s): {columns[0]} (left) | "
                                   f"{columns[1]} (right), enlarged{more}", fill="black", font=font)
            room_w, room_h = (TILE_W - 3 * 4) // 2, TILE_H - TILE_HEAD - 4
            for t, box in enumerate(boxes[:n]):
                tx = PAD + (t % per_line) * (TILE_W + PAD)
                ty = sy + 22 + (t // per_line) * (TILE_H + PAD)
                z = _zoom(box, room_w, room_h)
                size = (max(1, round((box[2] - box[0]) * z)), max(1, round((box[3] - box[1]) * z)))
                how = f"x{z}" if isinstance(z, int) else "shrunk to fit"
                dr.rectangle([tx, ty, tx + TILE_W, ty + TILE_H], outline="#888888")
                dr.text((tx + 4, ty + 2), f"{t} ({box[0]},{box[1]})-({box[2]},{box[3]}) {how}",
                        fill="black", font=font)
                resample = Image.NEAREST if isinstance(z, int) else Image.BILINEAR
                img.paste(a.crop(box).resize(size, resample), (tx + 4, ty + TILE_HEAD + 2))
                img.paste(b.crop(box).resize(size, resample), (tx + 8 + room_w, ty + TILE_HEAD + 2))
        drawn.append(n)
        y += height
    img.save(out, quality=88)
    return drawn
