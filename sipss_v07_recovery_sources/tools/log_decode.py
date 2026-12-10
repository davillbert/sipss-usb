"""Decode SIPSS bench journal. CRC protects each raw acquisition; missing samples remain blank."""
import argparse
import csv
import struct
import zlib
from pathlib import Path
from sensor_decode import decode
from log_metadata import FIELDS, clean_metadata, read_binary_metadata

RECORD_SIZE = 64
MAGIC = b'LOG1'
COLUMNS = ('record','uptime_ms','imu_id','baro_id','baro_addr','imu_init','baro_init',
           'imu_valid','baro_valid','imu_temp_c','ax_g','ay_g','az_g','gx_dps','gy_dps','gz_dps',
           'baro_temp_c','pressure_pa')

def records(data):
    if len(data) % RECORD_SIZE:
        raise ValueError('Truncated journal: expected multiple of 64 bytes')
    for off in range(0,len(data),RECORD_SIZE):
        b=data[off:off+RECORD_SIZE]
        seq,=struct.unpack_from('<I',b)
        crc,reserved=struct.unpack_from('<II',b,52)
        if seq!=off//RECORD_SIZE or b[60:]!=MAGIC or reserved or crc!=zlib.crc32(b[:52])&0xffffffff:
            raise ValueError(f'Invalid journal record {off//RECORD_SIZE}: sequence/commit/CRC')
        yield {'record':seq,**decode(b[4:52])}

def export_csv(data,path,metadata=None):
    # Validate all data first; do not silently export corrupted records.
    rows=list(records(data))
    meta=clean_metadata(metadata)
    with open(path,'w',encoding='utf-8',newline='') as f:
        w=csv.DictWriter(f,fieldnames=COLUMNS+FIELDS);w.writeheader();w.writerows({**row, **meta} for row in rows)
    return len(rows)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('input');p.add_argument('output');a=p.parse_args()
    data=Path(a.input).read_bytes()
    print(f'{export_csv(data,a.output,read_binary_metadata(a.input,data))} records')
if __name__=='__main__':main()
