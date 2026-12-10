import sys
from pathlib import Path
import struct
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from sensor_decode import decode, dps310_coeff

class SensorTest(unittest.TestCase):
    def test_imu_and_baro(self):
        b = bytearray(48)
        b[0:5] = bytes([1,15,0x47,0x10,0x77])
        b[6:10] = struct.pack('<I',123)
        b[10:24] = struct.pack('>7h',0,2048,-2048,0,16384,-16384,0)
        # c0=40, c1=-1, c00=100000, c10=0; other coeffs zero.
        b[30:33] = bytes([2,0x8f,0xff])
        b[33:36] = bytes([0x18,0x6a,0x00])
        d = decode(b)
        self.assertEqual((d['ax_g'],d['ay_g'],d['gx_dps'],d['gy_dps']), (1,-1,1000,-1000))
        self.assertEqual(d['pressure_pa'],100000)
        self.assertEqual(d['baro_temp_c'],20)
        self.assertEqual(dps310_coeff(b[30:48])[:4],(40,-1,100000,0))
    def test_missing_and_invalid(self):
        b=bytearray(48); b[0]=1
        d=decode(b); self.assertFalse(d['imu_valid']); self.assertNotIn('pressure_pa',d)
        b[1]=5; b[10:12]=b'\x80\x00'; self.assertFalse(decode(b)['imu_valid'])
        with self.assertRaises(ValueError): decode(b'')
if __name__ == '__main__': unittest.main()
