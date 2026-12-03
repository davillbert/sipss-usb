"""SIPSS diagnostic bench console. USB CDC protocol v2; no physical output commands."""
import argparse
import cmd
import struct
import time
import zlib
from pathlib import Path
from usb_flash import Boot, serial, list_ports

NAMES = ('BOOT','FW1','FW2')
PING, BEGIN, DATA, END, ABORT = 1, 0x10, 0x11, 0x12, 0x13
RESET, BOOT, STAY, RUN = 0x21, 0x22, 0x23, 0x24
GET, SET, FIELD, SIM = 0x30, 0x31, 0x32, 0x40

class Link:
    def __init__(self, port=None):
        self.port = port
        self.device = None
        self.info = None
    def close(self):
        device, self.device = self.device, None
        self.info = None
        if device:
            try: device.close()
            except (OSError, serial.SerialException): pass
    def connect(self, expected=None, timeout=18):
        self.close()
        until = time.monotonic()+timeout
        while time.monotonic()<until:
            ports = [p.device for p in list_ports.comports() if p.vid==0x0483 and p.pid==0x5740]
            if self.port:
                ports = [self.port]
            if len(ports)>1:
                raise RuntimeError('Multiple matching COM ports; use --port COMx')
            for name in ports:
                try:
                    self.device=Boot(name)
                    info=self.device.transact(PING,b'',0.7)
                    if len(info)!=6 or info[0]!=2 or info[5]>2:
                        raise RuntimeError('Expected USB protocol v2; flash new full HEX first')
                    if expected is None or info[5]==expected:
                        self.info=info
                        print(f'[OK] {name}: {NAMES[info[5]]}')
                        return
                    self.close()
                except (OSError, serial.SerialException, TimeoutError):
                    self.close()
                except RuntimeError:
                    self.close()
                    raise
            time.sleep(.25)
        raise TimeoutError('USB reconnect timeout. Check COM port and image.')
    def request(self, c, p=b'', timeout=2):
        if self.device is None:
            raise RuntimeError('Not connected; use reconnect')
        return self.device.transact(c,p,timeout)
    def ok(self,c,p=b'',timeout=2):
        r=self.request(c,p,timeout)
        if not r or r[0]:
            raise RuntimeError(f'command 0x{c:02x}: status {r[0] if r else "empty"}')
        return r[1:]
    def ping(self):
        self.info=self.request(PING)
        if len(self.info)!=6 or self.info[0]!=2 or self.info[5]>2:
            raise RuntimeError('Unexpected PING response')
        return self.info
    @property
    def image(self): return self.info[5] if self.info is not None else None
    def transition(self, command, expected, payload=b'', timeout=3, delay=.7):
        # A reset may remove the Windows serial handle before the ACK is read.
        # Never retry a transition blindly: verify the new image with PING.
        try:
            self.ok(command, payload, timeout)
        except (OSError, serial.SerialException, TimeoutError) as exc:
            print(f'[INFO] Transition ACK unavailable: {exc}; checking new USB session')
        self.close()
        time.sleep(delay)
        self.connect(expected, timeout=25)
    def boot(self):
        if self.image is None:
            self.connect()
        if self.image != 0:
            self.transition(BOOT, 0)
        self.ok(STAY)
    def run(self,slot):
        self.boot()
        self.transition(RUN, slot, bytes([slot]), timeout=10, delay=1)
    def fields(self):
        out={}
        for i in range(32):
            r=self.request(FIELD,bytes([i]))
            if r==b'\x01': break
            if len(r)<3 or r[0]: raise RuntimeError('Bad field info')
            out[r[2:].decode('ascii')]=(i,bool(r[1]))
        return out
    def update(self,slot,path):
        raw=Path(path).read_bytes()
        base,cap=(0x08010000,320*1024) if slot==1 else (0x08060000,640*1024)
        if not 8<=len(raw)<=cap: raise ValueError('Invalid file length')
        sp,pc=struct.unpack_from('<II',raw)
        if not (0x20000000<=sp<=0x20020000 and sp%8==0 and pc&1 and base<=(pc&~1)<base+len(raw)):
            raise ValueError('Wrong image slot or invalid vector table; use matching .bin')
        info=self.ping()
        if info[1]==slot and info[slot+1]: raise RuntimeError('Selected valid image is protected; switch to other slot first')
        self.boot()
        started=False
        try:
            self.ok(BEGIN,struct.pack('<BII',slot,len(raw),zlib.crc32(raw)&0xffffffff),60)
            started=True
            for off in range(0,len(raw),256):
                self.ok(DATA,struct.pack('<I',off)+raw[off:off+256],5)
                print(f'\r{min(off+256,len(raw))}/{len(raw)}',end='',flush=True)
            print()
            self.ok(END,bytes([slot]),15)
        except BaseException:
            if started:
                try: self.ok(ABORT)
                except Exception: pass
            raise
        print(f'[OK] {NAMES[slot]} written; remains in BOOT. Use fw1/fw2 to run.')

class Console(cmd.Cmd):
    intro='SIPSS USB Console v0.3.1 — diagnostic bench; help for commands'
    def __init__(self,link):
        super().__init__(); self.link=link; self.refresh()
    def refresh(self):
        image = self.link.image
        self.prompt=f'sipss[{NAMES[image] if image is not None else "DISCONNECTED"}]> '
    def onecmd(self,line):
        try: return super().onecmd(line)
        except (OSError, TimeoutError, serial.SerialException) as e:
            self.link.close()
            print('[ERROR]',e, '; use reconnect')
        except (RuntimeError, ValueError, KeyError) as e:
            print('[ERROR]',e)
        finally: self.refresh()
    def emptyline(self): pass
    def do_ping(self,arg):
        """ping — current image and validity metadata"""
        i=self.link.ping(); print(f'[OK] image={NAMES[i[5]]} selected={i[1]} fw1_valid={i[2]} fw2_valid={i[3]}')
    do_info=do_ping
    def do_fields(self,arg):
        """fields — list field names and access rights"""
        for name,(_,rw) in self.link.fields().items(): print(f'{name:20} u32 {"RW" if rw else "RO"}')
    def do_get(self,arg):
        """get <field> — read a field"""
        i,_=self.link.fields()[arg.strip()]; v,=struct.unpack('<I',self.link.ok(GET,bytes([i]))); print(f'{arg.strip()} = {v}')
    def do_set(self,arg):
        """set <field> <value> — change RAM test parameter"""
        name,value=arg.split(); i,rw=self.link.fields()[name]
        if not rw: raise ValueError('Read-only field')
        v=int(value,0)
        if not 0<=v<=0xffffffff: raise ValueError('u32 out of range')
        result,=struct.unpack('<I',self.link.ok(SET,struct.pack('<BI',i,v))); print(f'[OK] {name} = {result}')
    def do_status(self,arg):
        """status — show all currently available fields"""
        for name,(i,_) in self.link.fields().items():
            v,=struct.unpack('<I',self.link.ok(GET,bytes([i]))); print(f'{name:20} {v}')
    def do_boot(self,arg):
        """boot — enter bootloader and hold it"""
        self.link.boot()
    do_stay=do_boot
    def do_fw1(self,arg):
        """fw1 — run primary image"""
        self.link.run(1)
    def do_fw2(self,arg):
        """fw2 — run backup image"""
        self.link.run(2)
    def do_reset(self,arg):
        """reset — reset MCU, reconnect after boot window"""
        self.link.transition(RESET, None, delay=5)
    def do_update(self,arg):
        """update fw1|fw2 <path to bin> — upload inactive slot"""
        slot,path=arg.strip().split(maxsplit=1)
        if slot not in ('fw1','fw2'): raise ValueError('Expected fw1 or fw2')
        self.link.update(int(slot[-1]),path.strip('"'))
    def do_sim(self,arg):
        """sim on|off — RAM-only simulation flag; no GPIO changes"""
        if arg not in ('on','off'): raise ValueError('sim on|off')
        self.link.ok(SIM,bytes([arg=='on'])); print('[OK] simulation only')
    def do_reconnect(self,arg):
        """reconnect — reconnect USB"""
        self.link.connect()
    def do_exit(self,arg): return True
    do_EOF=do_exit
    do_quit=do_exit

def main():
    parser=argparse.ArgumentParser(description=__doc__); parser.add_argument('--port'); args=parser.parse_args()
    link=Link(args.port)
    try: link.connect(); Console(link).cmdloop()
    finally: link.close()
if __name__=='__main__': main()
