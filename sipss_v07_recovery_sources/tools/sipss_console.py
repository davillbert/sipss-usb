"""SIPSS diagnostic bench console. USB CDC protocol v2; no physical output commands."""
import argparse
import cmd
import struct
import time
import threading
import multiprocessing
import zlib
from pathlib import Path
from usb_flash import Boot, serial, list_ports
from sensor_decode import decode
from log_decode import records, export_csv, RECORD_SIZE
from log_metadata import now_iso, save_binary_metadata
from sipss_live_telemetry import LiveTelemetry

NAMES = ('BOOT','FW1','FW2')
PING, BEGIN, DATA, END, ABORT = 1, 0x10, 0x11, 0x12, 0x13
RESET, BOOT, STAY, RUN = 0x21, 0x22, 0x23, 0x24
GET, SET, FIELD, SIM = 0x30, 0x31, 0x32, 0x40
XFIELD, XGET, XSET = 0x42, 0x43, 0x44
LOG_INFO, LOG_CONTROL, LOG_READ = 0x45, 0x46, 0x47
FIELD_TYPES = ("u32", "bool", "f32")

def decode_field(typ,raw):
    if typ==2:return struct.unpack('<f',raw)[0]
    v,=struct.unpack('<I',raw)
    return bool(v) if typ==1 else v

def format_field(v):
    if v is None:return 'N/A (no recent measurement)'
    return f'{v:.5f}' if isinstance(v,float) else str(v)

class Link:
    def __init__(self, port=None):
        self.port = port
        self.device = None
        self.info = None
        self.recording_started_at_pc = None
        self.recording_stopped_at_pc = None
    def close(self):
        device, self.device = self.device, None
        self.info = None
        self.recording_started_at_pc = None
        self.recording_stopped_at_pc = None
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
        first=self.request(XFIELD,b'\x00')
        extended=first!=b'\x05'
        for i in range(64):
            r=(first if i==0 else self.request(XFIELD,bytes([i]))) if extended else self.request(FIELD,bytes([i]))
            if r==b'\x01': break
            n=3 if extended else 2
            if len(r)<=n or r[0] or (extended and r[2]>=len(FIELD_TYPES)): raise RuntimeError('Bad field info')
            out[r[n:].decode('ascii')]=(i,bool(r[1]),r[2] if extended else 0,extended)
        return out
    def field_value(self,entry):
        i,rw,typ,ext=entry
        r=self.request(XGET if ext else GET,bytes([i]))
        if ext and r==b'\x07': return None
        if len(r)!=5 or r[0]: raise RuntimeError(f'field read failed: {r.hex()}')
        return decode_field(typ,r[1:])
    def log_info(self):
        r=self.ok(LOG_INFO)
        if len(r)!=14 or r[0]!=1: raise RuntimeError('Unsupported log format')
        count,capacity,rate=struct.unpack_from('<III',r,2)
        if count>capacity or capacity!=4096: raise RuntimeError('Bad journal size')
        return r[1],count,capacity,rate
    def download_log(self,path):
        flags,count,_,_=self.log_info()
        if not flags&8: raise RuntimeError('Incompatible BOOT layout: flash new full image')
        if flags&1: raise RuntimeError('Stop recording before download')
        data=bytearray()
        for off in range(0,count*RECORD_SIZE,256):
            n=min(256,count*RECORD_SIZE-off)
            r=self.ok(LOG_READ,struct.pack('<IH',off,n),timeout=5)
            if len(r)!=n: raise RuntimeError('Short journal read')
            data.extend(r)
        list(records(data))
        path=Path(path)
        meta = dict(recording_started_at_pc=self.recording_started_at_pc,
                    recording_stopped_at_pc=self.recording_stopped_at_pc,
                    downloaded_at_pc=now_iso())
        if path.suffix.lower()=='.csv': export_csv(data,path,meta)
        else:
            path.write_bytes(data)
            save_binary_metadata(path,data,meta)
        print('[INFO] PC timestamps:', meta)
        print(f'[OK] {count} records, {len(data)} bytes -> {path}')
    def update(self,slot,path):
        raw=Path(path).read_bytes()
        base,cap=(0x08010000,320*1024) if slot==1 else (0x08060000,384*1024)
        if not 8<=len(raw)<=cap: raise ValueError('Invalid file length')
        sp,pc=struct.unpack_from('<II',raw)
        if not (0x20000000<=sp<=0x20020000 and sp%8==0 and pc&1 and base<=(pc&~1)<base+len(raw)):
            raise ValueError('Wrong image slot or invalid vector table; use matching .bin')
        info=self.ping()
        if info[1]==slot and info[slot+1]: raise RuntimeError('Selected valid image is protected; switch to other slot first')
        self.boot()
        if self.request(0x48)!=b"\x00LOG7":
            raise RuntimeError("Incompatible BOOT layout: install matching full HEX via DFU first")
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
    intro='SIPSS USB Console v0.9-PC — sensor bench / live telemetry; help for commands'
    def __init__(self,link):
        super().__init__(); self.link=link; self.usb_lock=threading.RLock(); self.telemetry=None; self.refresh()
    def refresh(self):
        image = self.link.image
        self.prompt=f'sipss[{NAMES[image] if image is not None else "DISCONNECTED"}]> '
    def onecmd(self,line):
        with self.usb_lock:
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
        """fields — list field names, types and access rights"""
        for name,(_,rw,typ,_) in self.link.fields().items(): print(f'{name:20} {FIELD_TYPES[typ]:4} {"RW" if rw else "RO"}')
    def do_get(self,arg):
        """get <field> — read current cached value; unavailable if stale"""
        name=arg.strip();v=self.link.field_value(self.link.fields()[name]);print(f'{name} = {format_field(v)}')
    def do_set(self,arg):
        """set <field> <value> — set a writable bench parameter"""
        name,value=arg.split();i,rw,typ,ext=self.link.fields()[name]
        if not rw: raise ValueError('Read-only field')
        v=int(value,0)
        if typ!=0 or not 0<=v<=0xffffffff: raise ValueError('Expected u32')
        result=decode_field(typ,self.link.ok(XSET if ext else SET,struct.pack('<BI',i,v)))
        print(f'[OK] {name} = {result}')
    def do_status(self,arg):
        """status — show all available fields"""
        for name,entry in self.link.fields().items(): print(f'{name:20} {format_field(self.link.field_value(entry))}')
    def do_log(self,arg):
        """log start|stop|status|erase CONFIRM|download <path.bin|csv>"""
        op,_,rest=arg.strip().partition(' ');rest=rest.strip()
        if op=='status' and not rest:
            flags,count,capacity,rate=self.link.log_info()
            print(f'active={bool(flags&1)} dirty={bool(flags&2)} full={bool(flags&4)} layout_ok={bool(flags&8)} io_error={bool(flags&16)}')
            print(f'records={count}/{capacity}; bytes={count*RECORD_SIZE}; rate={rate} Hz')
        elif op in ('start','stop') and not rest:
            self.link.ok(LOG_CONTROL,bytes([op=='start']))
            if op=='start':
                self.link.recording_started_at_pc=now_iso()
                self.link.recording_stopped_at_pc=None
            elif self.link.recording_started_at_pc and self.link.recording_stopped_at_pc is None:
                self.link.recording_stopped_at_pc=now_iso()
            print('[OK]',op)
        elif op=='erase' and rest=='CONFIRM':
            self.link.ok(LOG_CONTROL,b'\x02ERAS',timeout=30)
            self.link.recording_started_at_pc=None
            self.link.recording_stopped_at_pc=None
            print('[OK] journal erased')
        elif op=='download' and rest: self.link.download_log(rest.strip('"'))
        else: raise ValueError('log start|stop|status|erase CONFIRM|download <path>')
    def do_fs(self,arg):
        """fs info|ls|get /logs/sensors.bin <local path> — one virtual journal file"""
        op,_,rest=arg.strip().partition(' ')
        if op=='info' and not rest: self.do_log('status')
        elif op=='ls' and not rest:
            flags,count,_,_=self.link.log_info()
            if not flags&8: raise RuntimeError('Incompatible BOOT layout')
            print(f'/logs/sensors.bin  {count*RECORD_SIZE} bytes')
        elif op=='get':
            remote,_,local=rest.partition(' ')
            if remote!='/logs/sensors.bin' or not local.strip(): raise ValueError('fs get /logs/sensors.bin <local path>')
            self.link.download_log(local.strip().strip('"'))
        else: raise ValueError('fs info|ls|get /logs/sensors.bin <local path>')
    def do_sensors(self,arg):
        """sensors — read current V4 IMU and barometer measurements (bench only)"""
        d=decode(self.link.ok(0x41, timeout=2))
        print(f"uptime={d['uptime_ms']} ms; IMU ID=0x{d['imu_id']:02X}; "
              f"BARO ID=0x{d['baro_id']:02X}; address=0x{d['baro_addr']:02X}")
        for name,value in d.items():
            if name in ('uptime_ms','imu_id','baro_id','baro_addr'): continue
            print(f'{name:20} {value:.4f}' if isinstance(value,float) else f'{name:20} {value}')
        if not d['imu_valid'] or not d['baro_valid']:
            print('[INFO] Missing recent sample or sensor initialization failed; retry sensors.')
    def stop_telemetry(self):
        if self.telemetry is not None:
            old,self.telemetry=self.telemetry,None
            old.close()
            print(f'[INFO] telemetry stopped; {old.samples} PC snapshots')
            if old.error: print('[ERROR] telemetry:',old.error)
    def do_uart(self,arg):
        """uart on | off | status — TX-only laboratory sample export; USB remains active"""
        op=arg.strip(); fields=self.link.fields()
        if "uart_tx_enabled" not in fields: raise RuntimeError("UART diagnostic export not supported by this firmware")
        if op in ("on","off"):
            i,rw,typ,ext=fields["uart_tx_enabled"]
            if not (rw and ext and typ==0): raise RuntimeError("Unexpected UART field format")
            result=decode_field(typ,self.link.ok(XSET,struct.pack("<BI",i,int(op=="on"))))
            print("[OK] UART TX", "enabled" if result else "disabled", "(USB remains active)")
        elif op=="status":
            for name in ("uart_tx_enabled","uart_tx_sent","uart_tx_dropped"):
                print(name,"=",self.link.field_value(fields[name]))
        else: raise ValueError("uart on | off | status")
    def do_telemetry(self,arg):
        """telemetry on [path.csv] | off | status | ack | rate <Hz> — separate read-only PC window"""
        op,_,rest=arg.strip().partition(' ');rest=rest.strip()
        if op=='on':
            if self.telemetry and self.telemetry.running(): raise ValueError('Telemetry already running')
            self.stop_telemetry()
            if self.link.image not in (1,2): raise ValueError('Telemetry requires FW1 or FW2')
            self.telemetry=LiveTelemetry(self.link,self.usb_lock,getattr(self,'telemetry_rate',5),rest.strip('"') or None)
            self.telemetry.start()
            print('[OK] telemetry window started; USB stays owned by console')
            print('[INFO] PC warning journal:',self.telemetry.warning_path)
        elif op=='ack' and not rest:
            if not self.telemetry:raise ValueError('Start telemetry first')
            self.telemetry.acknowledge_warning()
            print('[INFO] PC acknowledgement requested; see telemetry window. No board command sent.')
        elif op=='off' and not rest:self.stop_telemetry()
        elif op=='status' and not rest:
            x=self.telemetry
            print(f'running={bool(x and x.running())}; snapshots={x.samples if x else 0}; rate={getattr(self,"telemetry_rate",5)} Hz')
            if x and x.error:print('[ERROR]',x.error)
        elif op=='rate':
            if self.telemetry and self.telemetry.running():raise ValueError('Use telemetry off before changing rate')
            rate=float(rest)
            if not 0.5<=rate<=10:raise ValueError('Expected 0.5–10 Hz')
            self.telemetry_rate=rate;print('[OK] PC telemetry rate',rate,'Hz')
        else:raise ValueError('telemetry on [path.csv] | off | status | ack | rate <Hz>')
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
    def do_m5(self,arg):
        """m5 on | off | auto | status — SpeedyBee pad M5 is PC8"""
        op=arg.strip()
        fields=self.link.fields()
        if 'm5_mode' not in fields: raise RuntimeError('This image has no M5 pad control; flash the new firmware')
        entry=fields['m5_mode']
        names={0:'auto',1:'on',2:'off'}
        if op in ('','status'):
            mode=self.link.field_value(entry)
            cond=self.link.field_value(fields['m5']) if 'm5' in fields else None
            print(f'pad M5 (PC8) = {names.get(mode, mode)}; condition m5 = {cond}')
            return
        value={'on':1,'off':2,'auto':0}.get(op)
        if value is None: raise ValueError('m5 on | off | auto | status')
        i,rw,typ,ext=entry
        if not (rw and ext and typ==0): raise RuntimeError('Unexpected M5 field format')
        self.link.ok(XSET,struct.pack('<BI',i,value))
        print('[OK] pad M5', op, '(PC8). on/off overrides the estimate until auto')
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
    console=Console(link)
    try: link.connect(); console.refresh(); console.cmdloop()
    finally:
        console.stop_telemetry(); link.close()
if __name__=='__main__':
    multiprocessing.freeze_support()
    main()
