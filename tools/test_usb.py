"""USB CDC test for standalone diagnostic echo firmware, not the application protocol."""
import argparse
import secrets
import sys
import time


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', help='Explicit diagnostic COM port; omit to list ports')
    ap.add_argument('--count', type=int, default=20)
    args = ap.parse_args()
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        ap.exit(2, 'Install pyserial: python -m pip install pyserial\n')
    if not args.port:
        for p in list_ports.comports():
            print(f'{p.device:8} {p.description} {p.hwid}')
        print('Specify the new USB CDC port explicitly with --port COMx.')
        return 0
    if not 1 <= args.count <= 1000:
        ap.error('--count must be 1..1000')
    try:
        with serial.Serial(args.port, 115200, timeout=1.0, write_timeout=1.0) as s:
            time.sleep(0.3)
            s.reset_input_buffer()
            for i in range(args.count):
                # Printable data only, one packet and one outstanding request.
                tx = b'ECHO-TEST-' + secrets.token_hex(8).encode('ascii') + b'\n'
                t = time.monotonic()
                if s.write(tx) != len(tx):
                    print('FAIL: incomplete write'); return 1
                s.flush()
                rx = s.read(len(tx))
                if rx != tx:
                    print(f'FAIL {i+1}: expected={tx!r} received={rx!r}'); return 1
                print(f'OK {i+1:03}/{args.count}: {len(rx)} bytes, {(time.monotonic()-t)*1000:.1f} ms')
                time.sleep(0.1)
    except (serial.SerialException, OSError) as e:
        print(f'USB error: {e}'); return 1
    print(f'PASS: {args.count}/{args.count} exact echoes')
    return 0

if __name__ == '__main__':
    sys.exit(main())
