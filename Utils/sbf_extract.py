#!/usr/bin/env python3
"""Extract the SBF block definitions from the mosaic Firmware Reference Guide (pdftotext -layout output).

Produces a JSON description of every block: number, name, header fields with byte offsets, and
sub-block definitions (with nested sub-blocks). Hand-checked afterwards: see sbf_report.txt.

Usage: sbf_extract.py g5.txt sbf.json appendixB.json

  g5.txt:          pdftotext -layout "mosaic-G5 Firmware v1.1.1 Reference Guide.pdf" g5.txt
  sbf.json:        the block definitions
  appendixB.json:  the Appendix B block list: number, Flex Rate / esoc bullet positions, time stamp type
"""
import json
import re
import sys

TYPE_SIZES = {'u1': 1, 'u2': 2, 'u4': 4, 'u8': 8, 'i1': 1, 'i2': 2, 'i4': 4, 'i8': 8, 'f4': 4, 'f8': 8, 'c1': 1}

FIELD_RE = re.compile(r'^\s*(?:Rev\s+\d+\s+)?([A-Za-z_][A-Za-z0-9_]*)\s+(u1|u2|u4|u8|i1|i2|i4|i8|f4|f8|c1)(\[[^\]]*\])?(?=\s|$)(.*)$')
SUBBLOCK_RE = re.compile(r'^\s*(?:Rev\s+\d+\s+)?([A-Za-z_][A-Za-z0-9_]*)\s+\.\.\.(?:\s|$)')
BLOCK_RE = re.compile(r'^([A-Za-z][A-Za-z0-9]*)\s+Number:\s*(\d+)\s*$')
SBDEF_RE = re.compile(r'^\s*([A-Za-z][A-Za-z0-9]*)\s+sub-block\s+de(?:ﬁ|fi)nition', re.I)
# Section titles start a new chapter part and end the block before
SECTION_RE = re.compile(r'^\s*4\.2\.\d+\s+[A-Z]|^\s*4\.3\s|^Appendix|^\s*Chapter\s')


def norm(line):
    return line.replace('−', '-').replace('ﬁ', 'fi').replace('ﬂ', 'fl').rstrip('\n')


def split_blocks(lines):
    """Return list of (name, number, [lines]) for the SBF Block Definitions chapter."""
    start = None
    for i, l in enumerate(lines):
        if re.match(r'^4\.2\s+SBF Block Definitions', l.strip()):
            start = i
    end = None
    for i in range(start, len(lines)):
        if re.match(r'^4\.3\s+SBF Change Log', lines[i].strip()):
            end = i
            break
    blocks = []
    cur = None
    for l in lines[start:end]:
        m = BLOCK_RE.match(l.strip())
        if m:
            if cur:
                blocks.append(cur)
            cur = [m.group(1), int(m.group(2)), []]
            continue
        if cur is not None:
            if SECTION_RE.match(l):
                blocks.append(cur)
                cur = None
                continue
            cur[2].append(l)
    if cur:
        blocks.append(cur)
    return blocks


def parse_table(lines):
    """Parse field rows. Returns list of dicts (name, type, arr, rest) and sub-block markers in order."""
    items = []
    for l in lines:
        if SBDEF_RE.match(l):
            break
        m = FIELD_RE.match(l)
        if m:
            name, typ, arr, rest = m.group(1), m.group(2), m.group(3), m.group(4)
            if name in ('Parameter',):
                continue
            items.append({'kind': 'field', 'name': name, 'type': typ, 'arr': arr[1:-1] if arr else None, 'rest': rest.strip()})
            continue
        m = SUBBLOCK_RE.match(l)
        if m:
            items.append({'kind': 'sub', 'name': m.group(1), 'rest': l.strip()})
    return items


def split_subdefs(lines):
    """Return ordered list of (subBlockName, [lines]) for the sub-block definitions after the main table."""
    out = []
    cur = None
    for l in lines:
        m = SBDEF_RE.match(l)
        if m:
            if cur:
                out.append(cur)
            cur = [m.group(1), []]
            continue
        if cur is not None:
            cur[1].append(l)
    if cur:
        out.append(cur)
    return out


def size_of(f):
    s = TYPE_SIZES[f['type']]
    if f['arr'] is None:
        return s, 1
    a = f['arr']
    if re.fullmatch(r'\d+', a):
        return s * int(a), int(a)
    return None, a  # Variable or padding


def layout(items):
    """Assign offsets. Stops at padding. Variable arrays get offset but no size."""
    off = 0
    fields = []
    subs = []
    for it in items:
        if it['kind'] == 'sub':
            subs.append({'marker': it['name'], 'offset': off})
            continue
        if it['name'].lower().startswith('padding'):
            continue
        size, count = size_of(it)
        fields.append({'name': it['name'], 'type': it['type'], 'offset': off, 'count': count, 'size': size})
        if size is None:
            # Variable-length array: nothing fixed after it
            off = None
            break
        off += size
    return fields, subs, off


def main():
    lines = [norm(l) for l in open(sys.argv[1], encoding='utf-8')]
    blocks = split_blocks(lines)
    result = []
    for name, number, blines in blocks:
        items = parse_table(blines)
        fields, subs, end = layout(items)
        subdefs = split_subdefs(blines)
        sb = []
        for sname, slines in subdefs:
            sitems = parse_table(slines)
            sfields, ssubs, send = layout(sitems)
            sb.append({'name': sname, 'fields': sfields, 'subs': ssubs, 'length': send})
        result.append({'name': name, 'number': number, 'fields': fields, 'subs': subs, 'headerEnd': end, 'subdefs': sb})
    json.dump(result, open(sys.argv[2], 'w'), indent=1)
    # Report
    for b in result:
        fl = ' '.join('%s:%s%s@%s' % (f['name'], f['type'], '' if f['count'] == 1 else '[%s]' % f['count'], f['offset']) for f in b['fields'])
        print('%-22s %5d end=%s subs=%s' % (b['name'], b['number'], b['headerEnd'], [s['marker'] for s in b['subs']]))
        print('    ' + fl)
        for s in b['subdefs']:
            sfl = ' '.join('%s:%s%s@%s' % (f['name'], f['type'], '' if f['count'] == 1 else '[%s]' % f['count'], f['offset']) for f in s['fields'])
            print('    SUB %s len=%s subs=%s' % (s['name'], s['length'], [x['marker'] for x in s['subs']]))
            print('        ' + sfl)


def appendix_b(lines, outfn):
    """Appendix B: block name, number, and the positions of the Flex Rate / esoc bullets relative to the time stamp column."""
    s = [i for i, l in enumerate(lines) if l.startswith('List of SBF Blocks')][-1]
    e = [i for i, l in enumerate(lines) if i > s and l.startswith('Appendix C')][0]
    res = {}
    for l in lines[s:e]:
        m = re.match(r'^([A-Za-z][A-Za-z0-9]+)\s+(\d{4})\s', l)
        if not m:
            continue
        ts = re.search(r'([RSE])\s*$', l)
        bul = [i for i, c in enumerate(l) if c == '\u2022']
        tpos = ts.start(1) if ts else None
        res[m.group(1)] = (int(m.group(2)), [tpos - b for b in bul], ts.group(1) if ts else None)
    json.dump(res, open(outfn, 'w'))


main()
appendix_b([norm(l) for l in open(sys.argv[1], encoding='utf-8')], sys.argv[3])
