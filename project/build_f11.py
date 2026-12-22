"""Local build of the four reviewed changes with unmodified upstream DSP payloads."""
import argparse, hashlib, importlib.util, os, struct, sys, tempfile, zipfile
from pathlib import Path
from datetime import datetime
root = Path(__file__).resolve().parent
os.chdir(root)
sys.dont_write_bytecode = True
os.environ.pop("MFI_DIR", None)
os.environ["ICONS_DIR"] = str(root/"assets-exit")
os.environ["MBEDTLS_DIR"] = str(root/"aa/third_party/mbedtls")
spec = importlib.util.spec_from_file_location("cplbuild", root/"cpl/tools/build.py")
b = importlib.util.module_from_spec(spec)
spec.loader.exec_module(b)
hashes = {'h264blob.bin': '0daf188619355a784363b12f2c3a650a9f0893221f135a00d336405d5391f46c', 'h264blob_2026684.bin': '204ab3d1f4ddec26db2101e1a9771f27dae0e2d51f29d35ec5979bfb717a5e5f', 'h264blob_2362232.bin': '994b349fd3314881ffcde9010bba790b24b52fc8376c5df6ffef0609f9f47100', 'h264blob_2362340.bin': 'd0cfcb829c735757e8180659f4fdc402fa2ea194c1e8ef28b069aaf4108d1b84', 'h264blob_2363004.bin': '609089a459e4a55b18074fead77fb6a6320d21368971f1dcddadc9dc2804f3cd'}

def require(ok, message):
    if not ok:
        raise SystemExit(message)

def decoder(image):
    name = "h264blob.bin" if image == "2356132" else f"h264blob_{image}.bin"
    blob = (root/"decoder-2026.12.16"/name).read_bytes()
    require(hashlib.sha256(blob).hexdigest()==hashes[name], f"SHA-256 mismatch in {name}")
    magic,fmt,address,length,checksum = struct.unpack_from("<5I",blob)
    data = blob[20:]
    require((magic,fmt)==(b.BLOB_FILE_MAGIC,b.BLOB_FILE_FORMAT) and len(data)==length and length%4==0
            and length>=0x24 and b.fnv1a(data)==checksum, f"Bad DSP file {name}")
    hdr = struct.unpack_from("<8I",data)
    require(hdr[0]==b.BLOB_HDR_MAGIC and hdr[1] in b.BLOB_HDR_VERSIONS
            and hdr[7]==address+length and all(address<=p<address+length for p in hdr[3:7]),
            f"Bad DSP header {name}")
    return blob, "Upstream 2026.12.16 / "+name

def inputs():
    for lib in ("faad2","lwip","monocypher","playfair"):
        b.third_party_sources(lib)
    with tempfile.TemporaryDirectory() as t:
        b.patched_tree(Path(t),"faad2","faad2-2.11.4-aac-eld.patch","faad2-2.11.4-sh4.patch")
    require((root/"aa/third_party/mbedtls/library/ecdsa.c").is_file(), "Missing mbedTLS")
    require(all((b.REALTEK_FW/f).is_file() for f in b.REALTEK_FW_FILES), "Missing firmware")
    require(all((root/f"assets-exit/icon_{i}.png").is_file() for i in [104,156,256]), "Missing icons")
    for image in b.DSP_IMAGES:
        decoder(image)
    print("Source inputs, FAAD2 patch, icons and all five release DSP files checked.",flush=True)

def sdk():
    for key in ("QNX_HOST","QNX_TARGET"):
        require(os.environ.get(key), f"Missing {key}. Use the QNX Momentics 6.3.0 SP3 SH-4 development environment.")
    tool=b.Tool()
    tools = ["ntosh-gcc-3.3.5","ntosh-g++-3.3.5","ntosh-ar","ntosh-as","ntosh-ld","ntosh-strip"]
    for p in [tool.bin/b.exe(x) for x in tools]+[tool.target/"shle/lib/libc.so.2",
             tool.host/"usr/lib/gcc-lib/sh-unknown-nto-qnx6.3.0/3.3.5/pic/libgcc.a"]:
        require(p.is_file(),f"Missing QNX tool or library {p}")
    print(tool.run("ntosh-gcc-3.3.5",["--version"]).splitlines()[0])

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-inputs", action="store_true",help="Validate source dependencies only")
    opt=parser.parse_args()
    inputs()
    if opt.check_inputs:
        return
    sdk()
    target=root/"output"/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    target.mkdir(parents=True,exist_ok=False)
    # Use the same input interface as build.py's TI stage. Everything else uses upstream's build.
    b.h264_blob=decoder
    sys.argv=[str(b.__file__),"--out",str(target)]
    require(b.main() in (None,0),"Build failed")
    archive=target/f"cic_cpl-{b.version()}.zip"
    with zipfile.ZipFile(archive) as z:
        require(z.testzip() is None,"Bad output zip")
        for name in ["CPPlugin.so","libcicplay.so","auxsrc","cicaalive","dspload"]:
            elf=z.read("CPL/"+name)
            require(elf[:6]==b"\x7fELF\x01\x01" and int.from_bytes(elf[18:20],"little")==42,
                    "Expected little-endian 32-bit SH ELF in "+name)
        for name,digest in hashes.items():
            require(hashlib.sha256(z.read("CPL/"+name)).hexdigest()==digest,name+" changed")
        require(not any(f.startswith("MFI/") for f in z.namelist()),"Unexpected private files")
    print("SH-4 build and archive checks complete.",archive)
    print("No MFi identity included. No vehicle compatibility test performed.")
if __name__=="__main__":
    main()
