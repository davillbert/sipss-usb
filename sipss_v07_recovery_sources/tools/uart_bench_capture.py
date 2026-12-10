#!/usr/bin/env python3
"""Capture raw laboratory sensor telemetry from a separate USB-UART receiver.
No transmit calls and no connection to an actuator or vehicle bus.
"""
import argparse, csv, struct, sys, zlib
from datetime import datetime
from sensor_decode import decode
from log_decode import COLUMNS

PREFIX=b'SIPSS1,'

def parse_line(line):
    line=line.rstrip(b'\r\n')
    # Recover if an earlier frame was cut off when the TX channel was disabled.
    start=line.rfind(PREFIX)
    if start<0: raise ValueError('no frame prefix')
    payload=line[start+len(PREFIX):]
    if len(payload)!=120: raise ValueError('bad frame length')
    raw=bytes.fromhex(payload.decode('ascii'))
    if len(raw)!=60: raise ValueError('bad payload length')
    seq,idx=struct.unpack_from('<II',raw)
    if struct.unpack_from('<I',raw,56)[0]!=(zlib.crc32(raw[:56])&0xffffffff):
        raise ValueError('bad frame CRC')
    return {'record':seq,'flash_record':None if idx==0xffffffff else idx,**decode(raw[8:56])}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port',required=True);p.add_argument('-o','--output',required=True)
    a=p.parse_args()
    import serial
    bad=good=0
    last=None
    # Exclusive creation avoids overwriting earlier experiments.
    with serial.Serial(a.port,115200,timeout=.25) as ser,open(a.output,'x',encoding='utf-8',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=(*COLUMNS,'flash_record','received_at_pc'))
        writer.writeheader();f.flush();buf=bytearray()
        print('Read-only UART capture; Ctrl+C to stop',flush=True)
        try:
            while True:
                chunk=ser.read(256)
                for b in chunk:
                    if b!=10:
                        buf.append(b)
                        if len(buf)>512: del buf[:-128]
                        continue
                    try: row=parse_line(bytes(buf))
                    except (ValueError,UnicodeError): bad+=1;buf.clear();continue
                    buf.clear(); seq=row['record']
                    if last is not None and seq<=last:
                        print('Sequence restarted or wrapped: start a separate CSV.',file=sys.stderr);return
                    last=seq
                    row['received_at_pc']=datetime.now().astimezone().isoformat(timespec='milliseconds')
                    writer.writerow(row);f.flush();good+=1
        except KeyboardInterrupt:pass
        finally:print(f'Captured {good}; rejected {bad} frames')
if __name__=='__main__':main()
