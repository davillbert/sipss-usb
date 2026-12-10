"""Decoder for read-only V4 USB sensor packet, wire version 1."""
import struct


def signed(value, bits):
    mask = 1 << (bits - 1)
    return (value ^ mask) - mask


def dps310_coeff(b):
    if len(b) != 18:
        raise ValueError('Expected 18 calibration bytes')
    c0 = signed((b[0] << 4) | (b[1] >> 4), 12)
    c1 = signed(((b[1] & 15) << 8) | b[2], 12)
    c00 = signed((b[3] << 12) | (b[4] << 4) | (b[5] >> 4), 20)
    c10 = signed(((b[5] & 15) << 16) | (b[6] << 8) | b[7], 20)
    return (c0, c1, c00, c10, *struct.unpack('>5h', b[8:]))


def decode(raw):
    if len(raw) != 48 or raw[0] != 1:
        raise ValueError('Unexpected V4 sensor packet; check firmware version')
    flags = raw[1]
    d = dict(uptime_ms=int.from_bytes(raw[6:10], 'little'), imu_id=raw[2],
             baro_id=raw[3], baro_addr=raw[4], imu_init=bool(flags & 1),
             baro_init=bool(flags & 2), imu_valid=False, baro_valid=False)
    if flags & 5 == 5:
        temp, ax, ay, az, gx, gy, gz = struct.unpack('>7h', raw[10:24])
        if -32768 not in (temp, ax, ay, az, gx, gy, gz):
            d.update(imu_valid=True, imu_temp_c=temp / 132.48 + 25,
                     ax_g=ax/2048, ay_g=ay/2048, az_g=az/2048,
                     gx_dps=gx*2000/32768, gy_dps=gy*2000/32768, gz_dps=gz*2000/32768)
    if flags & 10 == 10:
        c0,c1,c00,c10,c01,c11,c20,c21,c30 = dps310_coeff(raw[30:48])
        p = int.from_bytes(raw[24:27], 'big', signed=True) / 524288
        t = int.from_bytes(raw[27:30], 'big', signed=True) / 524288
        d.update(baro_valid=True, baro_temp_c=c0/2+c1*t,
                 pressure_pa=c00+p*(c10+p*(c20+p*c30))+t*c01+t*p*(c11+p*c21))
    return d
