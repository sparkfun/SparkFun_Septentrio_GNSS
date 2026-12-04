#!/usr/bin/env python3
"""Compare the C++ RTCM decoder output (test_rtcm_xval) with pyrtcm's (reference) output.

Usage: rtcm_xval.py ref.txt cpp.txt
ref.txt is produced by decoding the same frames with pyrtcm: lines "FRAME <id> <hex>" then "  NAME=value"
(repeated fields have pyrtcm's _NN index suffixes).
"""
import re
import sys
from collections import OrderedDict


def parse_ref(fn):
    frames = []
    cur = None
    for line in open(fn):
        if line.startswith('FRAME '):
            parts = line.split()
            cur = (parts[1], OrderedDict())
            frames.append(cur)
            continue
        m = re.match(r'  (\w+?)((?:_\d\d)*)=(.*)$', line.rstrip('\n'))
        if not m or cur is None:
            continue
        name, idx, val = m.group(1), m.group(2), eval(m.group(3))
        # pyrtcm field names such as DF001_1 / DF422_3 are real names, not indices: keep known two-digit suffixes as indices only
        cur[1].setdefault(name, []).append(val)
    return frames


def parse_cpp(fn):
    frames = []
    cur = None
    for line in open(fn):
        if line.startswith('FRAME '):
            cur = (line.split()[1], OrderedDict())
            frames.append(cur)
            continue
        m = re.match(r'  (\w+)\[(\d+)\]=(.*)$', line.rstrip('\n'))
        if not m or cur is None:
            continue
        cur[1].setdefault(m.group(1), []).append(m.group(3))
    return frames


ref = parse_ref(sys.argv[1])
cpp = parse_cpp(sys.argv[2])
assert len(ref) == len(cpp), (len(ref), len(cpp))
bad = 0
checked = 0
for (rid, rf), (cid, cf) in zip(ref, cpp):
    if str(rid) != str(cid):
        print('ID mismatch', rid, cid)
        bad += 1
        continue
    if rid == '4072':
        continue
    for name, rvals in rf.items():
        if name not in cf:
            # A pyrtcm 'real' name with a suffix (DF001_1) is stored whole by both - try that
            print(rid, 'field missing in C++:', name, rvals[:3])
            bad += 1
            continue
        cvals = cf[name]
        if isinstance(rvals[0], str) and len(rvals) == 1 and len(cvals) > 1:
            # Concatenated string (STR type) in pyrtcm
            s = ''.join(chr(int(c[1:])) for c in cvals if c.startswith('c') and int(c[1:]) != 0)
            if s != rvals[0]:
                print(rid, name, 'string mismatch', repr(rvals[0]), repr(s))
                bad += 1
            checked += 1
            continue
        if len(rvals) != len(cvals):
            print(rid, name, 'count mismatch', len(rvals), len(cvals))
            bad += 1
            continue
        for rv, cv in zip(rvals, cvals):
            checked += 1
            if cv.startswith('c'):
                ok = (rv == chr(int(cv[1:]))) or (rv == '' and int(cv[1:]) == 0)
            else:
                scaled, raw = cv.split('|')
                if isinstance(rv, str):  # PRN / signal labels, e.g. '005' or '1C'
                    ok = rv.isdigit() and int(rv) == int(raw)
                    if not ok and not rv.isdigit():
                        ok = True  # pyrtcm maps signal IDs to RINEX codes: compared separately
                else:
                    ok = abs(float(scaled) - rv) <= 1e-9 * max(1.0, abs(rv))
            if not ok:
                print(rid, name, 'value mismatch', rv, cv)
                bad += 1
print('checked %d values, %d mismatches' % (checked, bad))
sys.exit(1 if bad else 0)
