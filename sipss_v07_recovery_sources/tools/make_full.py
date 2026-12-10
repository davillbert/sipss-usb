"""Merge three HEX files and seed valid metadata for both application images."""
import sys, struct, zlib
from pathlib import Path
from merge_hex import load, save

def main():
    out, boot, fw1, fw2 = sys.argv[1:]
    mem={}
    values=[]
    for path,base,limit in ((boot,0x08000000,0xc000),(fw1,0x08010000,0x50000),(fw2,0x08060000,0x60000)):
        m={}; load(path,m)
        if not m or min(m)!=base or max(m)>=base+limit: raise ValueError(f'Invalid range: {path}')
        raw=Path(path).with_suffix('.bin').read_bytes()
        if not 8<=len(raw)<=limit or any(raw[a-base]!=v for a,v in m.items()): raise ValueError(f'HEX/BIN mismatch: {path}')
        if base==0x08000000 and (len(raw)!=0xc000 or raw[-4:]!=b"LOG7"):
            raise ValueError("New BOOT layout tag missing; rebuild all images")
        mem.update({base+i:b for i,b in enumerate(raw)})
        values.append((len(raw),zlib.crc32(raw)&0xffffffff))
    a,b=values[1:]
    meta=struct.pack('<9I',0x53504953,1,*a,*b,1,1,0)
    meta+=struct.pack('<I',zlib.crc32(meta)&0xffffffff)
    mem.update({0x0800c000+i:b for i,b in enumerate(meta)})
    save(out,mem)
if __name__=='__main__': main()
