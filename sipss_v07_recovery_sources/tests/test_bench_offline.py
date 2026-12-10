import struct, zlib, unittest, sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import numpy as np
from bench_vertical_offline import vertical_trend
from uart_bench_capture import parse_line

class Tests(unittest.TestCase):
    def test_trend(self):
        t=np.arange(0,12,.25);v,se,n=vertical_trend(t,3*t+1)
        self.assertTrue(np.isfinite(v).any());np.testing.assert_allclose(v[np.isfinite(v)],3,atol=1e-12)
        self.assertTrue(np.nanmax(se)<1e-12);self.assertTrue(np.isnan(v[0]) and np.isnan(v[-1]))
    def test_gaps(self):
        t=np.r_[np.arange(0,5,.25),np.arange(10,15,.25)];h=t.copy();h[7]=np.nan
        v,se,n=vertical_trend(t,h)
        self.assertTrue(np.isnan(v[7]) and np.isnan(v[19]) and np.isnan(v[20]));self.assertTrue(np.isfinite(v).any())
    def test_frame(self):
        raw=bytearray(48);raw[0]=1;raw[2]=0x47;raw[6:10]=struct.pack('<I',123)
        payload=struct.pack('<II',17,5)+raw;payload+=struct.pack('<I',zlib.crc32(payload)&0xffffffff)
        line=b'SIPSS1,'+payload.hex().encode()+b'\n';self.assertEqual(len(line),128)
        d=parse_line(b'partial'+line);self.assertEqual(d['record'],17);self.assertEqual(d['flash_record'],5);self.assertEqual(d['uptime_ms'],123)
        with self.assertRaises(ValueError):parse_line(line[:-3]+b'ff\n')
        with self.assertRaises(ValueError):parse_line(line[:-8])
if __name__=='__main__':unittest.main()
