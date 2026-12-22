#!/usr/bin/env python3
"""wordswap.py blob.bin blob_be.bin [length]: trim blob.bin to `length` bytes (rounded up to 4) if given,
rewrite it trimmed, and write a copy with every 32-bit word byte-reversed (the boot table stores words
big-endian)."""
import sys


def main() -> int:
    src, dst = sys.argv[1], sys.argv[2]
    data = open(src, "rb").read()
    if len(sys.argv) > 3:
        n = (int(sys.argv[3], 0) + 3) & ~3
        if n > len(data):
            print(f"length {n} > file {len(data)}", file=sys.stderr)
            return 1
        data = data[:n]
        open(src, "wb").write(data)
    if len(data) % 4:
        print("size not a multiple of 4", file=sys.stderr)
        return 1
    out = bytearray(len(data))
    for i in range(0, len(data), 4):
        out[i:i + 4] = data[i:i + 4][::-1]
    open(dst, "wb").write(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
