#!/usr/bin/env python3
"""Generate CarPlay OEM exit icon PNGs from a glyph image (URL or local file).

Fetches a glyph PNG (default: andrewtavis/sf-symbols-online car.fill.png) at build/setup
time so no third-party icon assets are committed to the repository, and writes square
CarPlay OEM icons into --out (outside the repo; the build takes them from ICONS_DIR and stages them
to the stick's ICONS/, installed to /mnt/hbdebug/cpl/icons/ by cpl_install.sh).

Modes:
  mask (default): solid white (#FFFFFF) glyph on transparent RGBA PNGs at
                  104x104, 156x156, 256x256 (CarPlay R29 prerendered=false).
  full:           solid white glyph on an opaque RGB background (no alpha) at
                  120x120, 180x180, 256x256 (CarPlay Table 23-35 prerendered=true).

Usage:
  python3 cpl/tools/make_oem_icon.py --out /path/to/icons
  python3 cpl/tools/make_oem_icon.py --out /path/to/icons --mode full --bg "#1C1C1E" --label BMW
  python3 cpl/tools/make_oem_icon.py --input /path/to/glyph.png --out /path/to/ICONS
"""
import argparse
import io
import re
import sys
import urllib.request
from pathlib import Path

try:
    from PIL import Image, ImageChops
except ImportError as exc:
    raise SystemExit("Pillow is required (pip install pillow)") from exc

DEFAULT_URL = "https://github.com/andrewtavis/sf-symbols-online/blob/master/glyphs/car.fill.png"
MASK_SIZES = (104, 156, 256)
FULL_SIZES = (120, 180, 256)
MAX_ICON_BYTES = 128 * 1024


def to_raw_url(url: str) -> str:
    m = re.match(r"^https://github\.com/([^/]+)/([^/]+)/blob/(.+)$", url)
    if m:
        return f"https://raw.githubusercontent.com/{m.group(1)}/{m.group(2)}/{m.group(3)}"
    return url


def parse_hex_rgb(value: str) -> tuple[int, int, int]:
    s = value.strip().lstrip("#")
    if not re.fullmatch(r"[0-9a-fA-F]{6}", s):
        raise SystemExit(f"invalid --bg color {value!r}: expected #RRGGBB")
    return (int(s[0:2], 16), int(s[2:4], 16), int(s[4:6], 16))


def load_source(input_path: str | None, url: str) -> Image.Image:
    if input_path:
        raw = Path(input_path).read_bytes()
    else:
        raw_url = to_raw_url(url)
        req = urllib.request.Request(raw_url, headers={"User-Agent": "bmw-cic-carplay-make-oem-icon"})
        with urllib.request.urlopen(req, timeout=30) as resp:
            if resp.status != 200:
                raise SystemExit(f"HTTP {resp.status} fetching {raw_url}")
            raw = resp.read()
    im = Image.open(io.BytesIO(raw))
    im.load()
    return im


def extract_alpha_mask(im: Image.Image) -> Image.Image:
    """Return an L-mode alpha mask cropped tightly to the glyph with a 2 px border."""
    rgba = im.convert("RGBA")
    alpha = rgba.getchannel("A")
    lo, hi = alpha.getextrema()
    if lo == 255 and hi == 255:
        # Opaque input (e.g. black glyph on white background): derive mask from luminance.
        gray = rgba.convert("L")
        corners = [
            gray.getpixel((0, 0)),
            gray.getpixel((gray.width - 1, 0)),
            gray.getpixel((0, gray.height - 1)),
            gray.getpixel((gray.width - 1, gray.height - 1)),
        ]
        bg_light = sum(corners) / 4.0 >= 128.0
        alpha = ImageChops.invert(gray) if bg_light else gray
    bbox = alpha.getbbox()
    if not bbox:
        raise SystemExit("source image is completely empty/transparent")
    cropped = alpha.crop(bbox)
    # Keep a 2 px transparent margin so Lanczos / sharpening never clips glyph edges.
    padded = Image.new("L", (cropped.width + 4, cropped.height + 4), 0)
    padded.paste(cropped, (2, 2))
    return padded


def render_icon(glyph_mask: Image.Image, size: int, mode: str, padding: float,
                bg_rgb: tuple[int, int, int], fg_rgb: tuple[int, int, int]) -> Image.Image:
    inner = max(1, int(round(size * (1.0 - 2.0 * padding))))
    gw, gh = glyph_mask.size
    scale = min(inner / gw, inner / gh)
    tw = max(1, int(round(gw * scale)))
    th = max(1, int(round(gh * scale)))

    resized = glyph_mask.resize((tw, th), Image.Resampling.BICUBIC)
    if scale > 1.5:
        # Tighten the upscaled alpha transition so small raster glyphs stay crisp at 256px
        # while retaining smooth ~1-2 px anti-aliasing.
        gain = min(scale, 4.0)
        lut = [
            max(0, min(255, int(round(127.5 + (v - 127.5) * gain))))
            for v in range(256)
        ]
        resized = resized.point(lut)

    canvas_alpha = Image.new("L", (size, size), 0)
    ox = (size - tw) // 2
    oy = (size - th) // 2
    canvas_alpha.paste(resized, (ox, oy))

    fg = Image.new("RGBA", (size, size), fg_rgb + (255,))
    fg.putalpha(canvas_alpha)

    if mode == "mask":
        return fg

    bg = Image.new("RGBA", (size, size), bg_rgb + (255,))
    comp = Image.alpha_composite(bg, fg)
    return comp.convert("RGB")  # Table 23-35: full-bleed icons must not include an alpha channel


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default=DEFAULT_URL, help=f"source glyph URL (default: {DEFAULT_URL})")
    ap.add_argument("--input", default=None, help="local PNG file instead of downloading --url")
    ap.add_argument("--out", required=True, help="output directory (outside the repo: the build's ICONS_DIR)")
    ap.add_argument("--mode", choices=("mask", "full"), default="mask",
                    help="mask = white on transparent (104/156/256, prerendered=false); "
                         "full = opaque RGB (120/180/256, prerendered=true)")
    ap.add_argument("--bg", default="#1C1C1E", help="background #RRGGBB for --mode full (default: #1C1C1E)")
    ap.add_argument("--fg", default="#FFFFFF", help="glyph #RRGGBB color (default: #FFFFFF)")
    ap.add_argument("--padding", type=float, default=None,
                    help="per-side margin fraction 0..0.4 (default: 0.14 for mask, 0.20 for full)")
    ap.add_argument("--label", default=None,
                    help="optional oemIconLabel to write to label.txt (omit to use default 'BMW')")
    args = ap.parse_args()

    padding = args.padding if args.padding is not None else (0.14 if args.mode == "mask" else 0.20)
    if not (0.0 <= padding <= 0.4):
        raise SystemExit(f"invalid --padding {padding}: expected 0.0..0.4")

    bg_rgb = parse_hex_rgb(args.bg)
    fg_rgb = parse_hex_rgb(args.fg)
    if args.mode == "mask" and fg_rgb != (255, 255, 255):
        print("warning: CarPlay Table 23-35 specifies solid white (#FFFFFF) for mask icons", file=sys.stderr)

    src = load_source(args.input, args.url)
    mask = extract_alpha_mask(src)
    if max(mask.size) < 104:
        print(f"note: source glyph is {mask.size[0]}x{mask.size[1]} px (upscaled for larger sizes)",
              file=sys.stderr)

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    # Remove old generated icon_*.png so switching mask <-> full leaves no mixed sizes.
    for old in out_dir.glob("icon_*.png"):
        old.unlink()

    sizes = MASK_SIZES if args.mode == "mask" else FULL_SIZES
    for sz in sizes:
        img = render_icon(mask, sz, args.mode, padding, bg_rgb, fg_rgb)
        dst = out_dir / f"icon_{sz}.png"
        img.save(dst, format="PNG", optimize=True)
        nbytes = dst.stat().st_size
        if nbytes > MAX_ICON_BYTES:
            raise SystemExit(f"{dst} is {nbytes} bytes (> {MAX_ICON_BYTES} byte limit)")
        print(f"wrote {dst} ({sz}x{sz}, {img.mode}, {nbytes} bytes, "
              f"prerendered={'false' if args.mode == 'mask' else 'true'})")

    label_path = out_dir / "label.txt"
    if args.label is not None:
        label = args.label.strip()
        if not (1 <= len(label) <= 31) or any(ord(c) < 0x20 or ord(c) > 0x7e for c in label):
            raise SystemExit("invalid --label: want 1..31 printable ASCII characters")
        label_path.write_text(label + "\n", encoding="ascii")
        print(f"wrote {label_path} ({label!r})")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
