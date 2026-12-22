#!/usr/bin/env python3
"""blob_patch.py [--image 2356132|2363004|2362340|2362232|2026684] BUILD_DSP_DIR [STOCK_IMAGE]: write BUILD_DSP_DIR/blob_patch.json, the facts the image
patch (dspload) needs, read from blob.bin's header. With STOCK_IMAGE the original .cinit words are checked
against the stock dvd_dm642.bin (read only). Refuses (exit 1) on any inconsistency."""
import hashlib
import json
import os
import struct
import sys

# per image: load address, file offsets of the two .cinit records, the tables' addresses, the terminator
IMAGES = {
    2356132: (0x819f30e0, 0x134ea4, 0x81983400, 0x134ee4, 0x81983434, 0x23f3a0),
    2363004: (0x819f70e0, 0x1362e4, 0x81983ba0, 0x136324, 0x81983bd4, 0x240e78),
    2362340: (0x819f70e0, 0x136074, 0x81983b00, 0x1360b4, 0x81983b34, 0x240be0),
    2362232: (0x819f70e0, 0x135fd4, 0x81983b80, 0x136014, 0x81983bb4, 0x240b74),
    2026684: (0x819f70e0, 0x0f314c, 0x81973f80, 0x0f318c, 0x81973fb4, 0x1eecb8),
}
MAGIC = 0x42435641               # 'AVCB' (bytes 41 56 43 42 in blob.bin)
HEADER_VERSIONS = (1, 2)
HEADER_FIELDS = ["magic", "version", "init", "fxns", "idma2", "orig_cal", "orig_idma2", "blob_end", "stats"]
HEADER_V2_FIELDS = ["ipc_read_hook", "ipc_write_hook"]
# the IPC call sites dspload re-points at the v2 hooks: (address, fetch packet); B reach +-4 MiB. The same in every
# image but 2026684, whose IPC code starts its main code section.
IPC_CALLS = ((0x81eed4d4, 0x81eed4c0), (0x81eed594, 0x81eed580))
IPC_CALLS_BY_IMAGE = {2026684: ((0x81ec3074, 0x81ec3060), (0x81ec3134, 0x81ec3120))}
GAP_END = 0x81ec0000


def die(msg: str) -> None:
    print("blob_patch: " + msg, file=sys.stderr)
    sys.exit(1)


def main() -> int:
    args = sys.argv[1:]
    image = 2356132
    if args[:1] == ["--image"]:
        image, args = int(args[1]), args[2:]
    if image not in IMAGES:
        die("unknown image %d" % image)
    LOAD_ADDR, CAL_REC, CAL_ADDR, IDMA2_REC, IDMA2_ADDR, STOCK_TERMINATOR = IMAGES[image]
    # 12 words: cal_viddec_fxns +0x04..+0x30; 4 words: cal_idma2_fxns +0x04..+0x10
    CAL_CINIT_FILE_OFS, IDMA2_CINIT_FILE_OFS, STOCK_LEN = CAL_REC + 12, IDMA2_REC + 12, image
    d = args[0]
    blob = open(os.path.join(d, "blob.bin"), "rb").read()
    blob_be = open(os.path.join(d, "blob_be.bin"), "rb").read()
    if len(blob) % 4 or len(blob) != len(blob_be):
        die("blob.bin / blob_be.bin sizes")
    for i in range(0, len(blob), 4):
        if blob[i:i + 4] != blob_be[i:i + 4][::-1]:
            die("blob_be.bin is not blob.bin word-reversed at %#x" % i)
    hdr = dict(zip(HEADER_FIELDS, struct.unpack_from("<9I", blob, 0)))
    if hdr["magic"] == MAGIC and hdr["version"] >= 2:
        hdr.update(zip(HEADER_V2_FIELDS, struct.unpack_from("<2I", blob, 0x24)))
        for name, (site, fp) in zip(HEADER_V2_FIELDS, IPC_CALLS_BY_IMAGE.get(image, IPC_CALLS)):
            disp = hdr[name] - fp
            if hdr[name] % 4 or not -0x400000 <= disp < 0x400000:
                die("%s %#x out of B reach of %#x" % (name, hdr[name], site))
    if hdr["magic"] != MAGIC or hdr["version"] not in HEADER_VERSIONS:
        die("bad header magic/version %#x/%d" % (hdr["magic"], hdr["version"]))
    if hdr["blob_end"] - LOAD_ADDR != len(blob):
        die("blob_end %#x does not match the file length %d" % (hdr["blob_end"], len(blob)))
    if hdr["blob_end"] > GAP_END:
        die("blob runs past the free gap")

    def word(addr: int) -> int:
        o = addr - LOAD_ADDR
        if not 0 <= o <= len(blob) - 4:
            die("address %#x outside the blob" % addr)
        return struct.unpack_from("<I", blob, o)[0]

    new_cal = [word(hdr["fxns"] + 4 * i) for i in range(1, 13)]
    new_idma2 = [word(hdr["idma2"] + 4 * i) for i in range(1, 5)]
    orig_cal_arr = word(hdr["orig_cal"])
    orig_idma2_arr = word(hdr["orig_idma2"])
    orig_cal = [word(orig_cal_arr + 4 * i) for i in range(1, 13)]
    orig_idma2 = [word(orig_idma2_arr + 4 * i) for i in range(1, 5)]
    for w in new_cal + new_idma2:
        if not LOAD_ADDR <= w < hdr["blob_end"]:
            die("table word %#x not inside the blob" % w)

    stock = None
    if len(args) > 1:
        img = open(args[1], "rb").read()
        if len(img) != STOCK_LEN:
            die("stock image length %d != %d" % (len(img), STOCK_LEN))
        rec = struct.unpack_from(">3I", img, CAL_REC)
        rec2 = struct.unpack_from(">3I", img, IDMA2_REC)
        if rec != (0x34, CAL_ADDR, 0) or rec2 != (0x14, IDMA2_ADDR, 0):
            die("stock .cinit records differ: %s %s" % (rec, rec2))
        if list(struct.unpack_from(">12I", img, CAL_CINIT_FILE_OFS)) != orig_cal:
            die("stock cal_viddec_fxns words differ from the blob's orig_cal")
        if list(struct.unpack_from(">4I", img, IDMA2_CINIT_FILE_OFS)) != orig_idma2:
            die("stock cal_idma2_fxns words differ from the blob's orig_idma2")
        if struct.unpack_from(">I", img, STOCK_TERMINATOR)[0] != 0:
            die("stock boot-table terminator not at %#x" % STOCK_TERMINATOR)
        stock = {"path": args[1], "length": len(img), "sha256": hashlib.sha256(img).hexdigest(),
                 "entry": "0x%08x" % struct.unpack_from(">I", img, 0)[0],
                 "terminator_file_offset": "0x%x" % STOCK_TERMINATOR, "cinit_words_checked": True}

    h = lambda v: "0x%08x" % v  # noqa: E731
    out = {
        "format": "dsp-h264 blob_patch 1",
        "load_addr": h(LOAD_ADDR),
        "length": len(blob),
        "length_rounded4": (len(blob) + 3) & ~3,
        "end_addr": h(hdr["blob_end"]),
        "blob_le": "blob.bin", "blob_le_sha256": hashlib.sha256(blob).hexdigest(),
        "blob_be": "blob_be.bin", "blob_be_sha256": hashlib.sha256(blob_be).hexdigest(),
        "boot_record": {"size": (len(blob) + 3) & ~3, "addr": h(LOAD_ADDR),
                        "data": "blob_be.bin bytes as they are (each 32-bit LE word of blob.bin byte-reversed)",
                        "where": "inserted before the stock terminator word at file 0x%x" % STOCK_TERMINATOR},
        "cinit_table_file_offset": h(CAL_CINIT_FILE_OFS),
        "cinit_table_addr": h(CAL_ADDR + 4),
        "table_words_new": [h(w) for w in new_cal],
        "table_words_orig": [h(w) for w in orig_cal],
        "idma2_cinit_file_offset": h(IDMA2_CINIT_FILE_OFS),
        "idma2_table_addr": h(IDMA2_ADDR + 4),
        "idma2_words_new": [h(w) for w in new_idma2],
        "idma2_words_orig": [h(w) for w in orig_idma2],
        "file_word_order": "big-endian: write each DSP word value with put_be32 at the file offset",
        "header_offset_of_fields": {k: 4 * i for i, k in enumerate(HEADER_FIELDS)},
        "header_values": {k: h(v) for k, v in hdr.items()},
        "header_size": 4 * len(HEADER_FIELDS) + (4 * len(HEADER_V2_FIELDS) if hdr["version"] >= 2 else 0),
        "stock_image": stock,
    }
    with open(os.path.join(d, "blob_patch.json"), "w") as f:
        json.dump(out, f, indent=2)
        f.write("\n")
    print(json.dumps({k: out[k] for k in ("load_addr", "length", "end_addr")}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
