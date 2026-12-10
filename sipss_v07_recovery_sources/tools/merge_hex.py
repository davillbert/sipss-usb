import sys


def load(path, mem):
    upper = 0
    with open(path, "r", encoding="ascii") as handle:
        for line in handle:
            line = line.strip()
            if not line.startswith(":"):
                continue
            count = int(line[1:3], 16)
            addr = int(line[3:7], 16)
            kind = int(line[7:9], 16)
            data = bytes(int(line[9 + i * 2:11 + i * 2], 16) for i in range(count))
            if kind == 0:
                base = upper + addr
                for i, byte in enumerate(data):
                    mem[base + i] = byte
            elif kind == 4:
                upper = int.from_bytes(data, "big") << 16
            elif kind == 1:
                break


def save(path, mem):
    lines = []
    addrs = sorted(mem)
    if not addrs:
        raise SystemExit("empty hex")
    i = 0
    while i < len(addrs):
        start = addrs[i]
        chunk = [mem[start]]
        j = i + 1
        while j < len(addrs) and addrs[j] == start + len(chunk) and len(chunk) < 16:
            chunk.append(mem[addrs[j]])
            j += 1
        if (start >> 16) != ((start + len(chunk) - 1) >> 16):
            cut = 0x10000 - (start & 0xFFFF)
            chunk = chunk[:cut]
            j = i + cut
        upper = (start >> 16) & 0xFFFF
        rec = [2, 0, 0, 4, upper >> 8, upper & 0xFF]
        rec.append((-(sum(rec))) & 0xFF)
        lines.append(":" + "".join("%02X" % b for b in rec))
        body = [len(chunk), (start >> 8) & 0xFF, start & 0xFF, 0] + chunk
        body.append((-(sum(body))) & 0xFF)
        lines.append(":" + "".join("%02X" % b for b in body))
        i = j
    lines.append(":00000001FF")
    with open(path, "w", encoding="ascii", newline="\n") as handle:
        handle.write("\n".join(lines) + "\n")


def main():
    if len(sys.argv) < 4:
        raise SystemExit("usage: merge_hex.py out.hex in1.hex in2.hex ...")
    mem = {}
    for path in sys.argv[2:]:
        load(path, mem)
    save(sys.argv[1], mem)
    print("merged", len(mem), "bytes ->", sys.argv[1])


if __name__ == "__main__":
    main()
