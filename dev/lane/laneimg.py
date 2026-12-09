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
