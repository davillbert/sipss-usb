import sys, struct, tempfile, unittest, zlib, csv
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from log_decode import records,export_csv

def record(i=0,flags=3):
    raw=bytearray(48);raw[:5]=bytes([1,flags,0x47,0x10,0x76]);raw[6:10]=struct.pack('<I',i*100)
    body=struct.pack('<I',i)+raw
    return body+struct.pack('<II',zlib.crc32(body)&0xffffffff,0)+b'LOG1'
class LogTest(unittest.TestCase):
    def test_valid(self):
        r=list(records(record()+record(1)))
        self.assertEqual([v['uptime_ms'] for v in r],[0,100]);self.assertNotIn('pressure_pa',r[0]);self.assertFalse(r[0]['imu_valid'])
    def test_corrupt(self):
        b=bytearray(record());b[20]^=1
        for x in (b, record()[:-1], record(1),record()[:-4]+b'xxxx'):
            with self.assertRaises(ValueError):list(records(x))
    def test_csv(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'a.csv';self.assertEqual(export_csv(record(),p),1)
            with p.open() as f: r=list(csv.DictReader(f))[0]
            self.assertEqual(r['pressure_pa'],'')
if __name__=='__main__':unittest.main()
