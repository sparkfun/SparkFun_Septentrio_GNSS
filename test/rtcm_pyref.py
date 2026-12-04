# Decode RTCM frames with pyrtcm (from source) and print field values, for cross-checking the C++ decoder.
import sys, types, glob
stub = types.ModuleType('pynmeagps')
class _S: pass
stub.SocketWrapper = _S
stub.ecef2llh = lambda *a, **k: None
stub.llh2ecef = lambda *a, **k: None
stub.haversine = lambda *a, **k: 0
stub.planar = lambda *a, **k: 0
stub.bearing = lambda *a, **k: 0
stub.area = lambda *a, **k: 0
sys.modules['pynmeagps'] = stub
sys.path.insert(0, sys.argv[1])
import pyrtcm
from pyrtcm import RTCMReader
out = open(sys.argv[3], 'w')
for fn in sys.argv[2].split(','):
    with open(fn, 'rb') as f:
        data = f.read()
    i = 0
    while i < len(data) - 6:
        if data[i] != 0xD3 or (data[i+1] & 0xFC):
            i += 1; continue
        n = ((data[i+1] & 3) << 8) | data[i+2]
        frame = data[i:i+n+6]
        if len(frame) < n + 6:
            break
        try:
            msg = RTCMReader.parse(frame)
        except Exception as e:
            i += 1; continue
        if msg is None or str(msg.identity).startswith('4076'):
            i += n + 6; continue
        out.write('FRAME %s %s\n' % (msg.identity, frame.hex()))
        for k, v in msg.__dict__.items():
            if k.startswith('_') or k in ('NSat','NSig','NCell'): continue
            out.write('  %s=%r\n' % (k, v))
        i += n + 6
print('done')
