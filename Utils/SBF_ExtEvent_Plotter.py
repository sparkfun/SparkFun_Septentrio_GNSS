# Extracts and plots the timing of SBF ExtEvent events

# Written by: Paul Clark and Claude
# Last update: December 17th, 2026

# Adapted from GNSS_Log_Integrity_Checker.py

# Reads a Septentrio SBF log file, extracts every valid (CRC-checked) ExtEvent block (5924), and plots the events
# as a scatter plot: the event count on the Y axis, the event TOW on the X axis. The plot is saved as a PDF.
#
# Use the plot to check:
#   That each successive event occurs at a later TOW than the previous one: the points should form a rising line
#   Whether any events have a Do-Not-Use TOW
#
# EventA and EventB have separate counts, each starting at zero and incrementing by one for each event. The two
# sources are plotted in different colours.
#
# The X axis is the ExtEvent TOW field, in seconds (TOW / 1000). The TOW field has millisecond resolution. (The
# full-resolution event time is TOW / 1000 + Offset - RxClkBias. That is printed for the out-of-order events.)
#
# Events with a Do-Not-Use TOW (4294967295) or WNc (65535) cannot be placed on the TOW axis. They are plotted as red
# crosses at the TOW of the previous valid event from the same source (or at the first valid TOW if there is none),
# so the count still shows where they occurred. They are also listed on the console.
#
# Out-of-order events (an event whose time is not later than the previous valid event from the same source) are
# plotted as orange diamonds and listed on the console. The order check uses WNc and TOW, so the TOW roll-over at the
# end of each week is not reported as out-of-order. (The X axis is TOW only: a log which spans a week roll-over will
# wrap back to the left of the plot. A warning is printed if that happens.)
#
# How the SBF blocks are found:
#
# Sync: '$' '@'
# CRC: two bytes, little endian. CRC-CCITT (polynomial 0x1021, seed 0), calculated from the ID to the end of the block
# ID: two bytes, little endian. Bits 0-12 are the block number; bits 13-15 are the block revision
# Length: two bytes, little endian. The length of the entire block, including the 8 header bytes. Always a multiple of 4
# Body: length - 8 bytes
#
# A candidate block is rejected if its length is less than 8 or not a multiple of 4, if it runs past the end of the
# file, or if the CRC fails. The search then continues from the byte after the rejected '$'. So, other data (NMEA,
# RTCM, etc.) and corrupt blocks are skipped.
#
# ExtEvent (block 5924) layout (offsets from the start of the block):
#   8  TOW       u4  ms     Do-Not-Use: 4294967295
#   12 WNc       u2  week   Do-Not-Use: 65535
#   14 Source    u1         1 = EventA, 2 = EventB
#   15 Polarity  u1         0 = rising edge, 1 = falling edge
#   16 Offset    f4  s      Do-Not-Use: -2e10
#   20 RxClkBias f8  ms     Do-Not-Use: -2e10
#   28 PVTAge    u2  0.01s  Do-Not-Use: 65535
#
# Usage:
#   python SBF_ExtEvent_Plotter.py logFile.sbf
#   python SBF_ExtEvent_Plotter.py logFile.sbf -o plot.pdf
#
# The plot is saved as logFile_ExtEvent.pdf by default.
#
# Needs matplotlib: pip install matplotlib


# SparkFun code, firmware, and software is released under the MIT License (http://opensource.org/licenses/MIT)
#
# The MIT License (MIT)
#
# Copyright (c) 2026 SparkFun Electronics
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.


import sys
import os
import struct
import binascii

EXTEVENT_BLOCK_NUMBER = 5924

TOW_DNU = 4294967295
WNC_DNU = 65535
F_DNU = -2e10 # Offset and RxClkBias Do-Not-Use value

SECONDS_PER_WEEK = 604800

SOURCE_NAMES = {1: 'EventA', 2: 'EventB'}
POLARITY_NAMES = {0: 'Rising Edge', 1: 'Falling Edge'}
SOURCE_COLOURS = {1: 'tab:blue', 2: 'tab:green'}

MAX_LISTED = 20 # The maximum number of Do-Not-Use and out-of-order events listed on the console, per source


def _make_crc16_table():
    """The SBF CRC-CCITT table: polynomial 0x1021"""
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
        table.append(crc)
    return table

CRC16_TABLE = _make_crc16_table()


def crc16ccitt_slow(data):
    """The SBF CRC-CCITT (polynomial 0x1021, seed 0) of data - table-driven, for reference"""
    crc = 0
    for byte in data:
        crc = ((crc << 8) & 0xFFFF) ^ CRC16_TABLE[((crc >> 8) ^ byte) & 0xFF]
    return crc


def crc16ccitt(data):
    """The SBF CRC-CCITT (polynomial 0x1021, seed 0) of data. binascii.crc_hqx is the same CRC, written in C: much faster"""
    return binascii.crc_hqx(data, 0)


def sourceName(source):
    return SOURCE_NAMES.get(source, 'Source %i' % source)


class SBF_ExtEvent_Plotter():

    def __init__(self, logFile:str = None, plotFile:str = None):
        self.filename = logFile
        self.plotFilename = plotFile

    def setFilename(self, logFile:str):
        self.filename = logFile

    def setPlotFilename(self, plotFile:str):
        self.plotFilename = plotFile

    def extractEvents(self):
        """Parse the file. Return the list of ExtEvent dicts, and the block statistics"""

        with open(self.filename, 'rb') as fi:
            data = fi.read()

        events = []
        stats = {'valid_blocks': 0, 'crc_failures': 0, 'extevent_blocks': 0, 'truncated': 0}
        counts = {} # The incremental count for each source

        filesize = len(data)
        pos = 0
        while True:
            pos = data.find(b'$@', pos)
            if (pos < 0) or (pos + 8 > filesize):
                break

            crc, ID, length = struct.unpack_from('<HHH', data, pos + 2)

            # Check the length
            if (length < 8) or ((length % 4) != 0):
                pos += 1 # Not a valid block. Keep searching from the byte after the '$'
                continue
            if pos + length > filesize:
                stats['truncated'] += 1 # Possibly a partial block at the end of the file
                pos += 1
                continue

            # Check the CRC: calculated from the ID to the end of the block
            if crc16ccitt(data[pos + 4 : pos + length]) != crc:
                stats['crc_failures'] += 1
                pos += 1
                continue

            stats['valid_blocks'] += 1

            blockNumber = ID & 0x1FFF
            revision = ID >> 13

            if (blockNumber == EXTEVENT_BLOCK_NUMBER) and (length >= 30):
                stats['extevent_blocks'] += 1
                TOW, WNc, source, polarity, offset, rxClkBias, PVTAge = struct.unpack_from('<IHBBfdH', data, pos + 8)
                count = counts.get(source, 0)
                counts[source] = count + 1
                events.append({
                    'byte': pos,
                    'revision': revision,
                    'count': count,
                    'TOW': TOW,
                    'WNc': WNc,
                    'source': source,
                    'polarity': polarity,
                    'offset': offset,
                    'rxClkBias': rxClkBias,
                    'PVTAge': PVTAge,
                    'dnu': (TOW == TOW_DNU) or (WNc == WNC_DNU),
                })

            pos += length # Move on to the next block

        return events, stats

    def checkEvents(self, events):
        """Flag the out-of-order events: not later than the previous valid event from the same source"""
        previous = {}
        for ev in events:
            ev['out_of_order'] = False
            ev['previous'] = None
            if ev['dnu']:
                continue
            key = (ev['WNc'], ev['TOW']) # Compare week and TOW, so the end-of-week TOW roll-over is not out-of-order
            prev = previous.get(ev['source'])
            if (prev is not None) and (key <= (prev['WNc'], prev['TOW'])):
                ev['out_of_order'] = True
                ev['previous'] = prev
            previous[ev['source']] = ev

    def eventTime(self, ev):
        """The full-resolution event time: TOW / 1000 + Offset - RxClkBias (s). None if any part is Do-Not-Use"""
        if ev['dnu'] or (ev['offset'] <= F_DNU / 2) or (ev['rxClkBias'] <= F_DNU / 2):
            return None
        return (ev['TOW'] / 1000.0) + ev['offset'] - (ev['rxClkBias'] / 1000.0)

    def describe(self, ev):
        return '%s count %i (byte %i): TOW %s WNc %s %s' % (
            sourceName(ev['source']), ev['count'], ev['byte'],
            'Do-Not-Use' if ev['TOW'] == TOW_DNU else '%.3f' % (ev['TOW'] / 1000.0),
            'Do-Not-Use' if ev['WNc'] == WNC_DNU else str(ev['WNc']),
            POLARITY_NAMES.get(ev['polarity'], 'Polarity %i' % ev['polarity']))

    def plotEvents(self):

        print('Reading:', self.filename)
        events, stats = self.extractEvents()
        self.checkEvents(events)

        print('Valid SBF blocks:', stats['valid_blocks'])
        if stats['crc_failures'] > 0:
            print('SBF CRC failures:', stats['crc_failures'])
        if stats['truncated'] > 0:
            print('Possible partial SBF block(s) at the end of the file:', stats['truncated'])
        print('Valid ExtEvent blocks:', stats['extevent_blocks'])

        sources = sorted(set(ev['source'] for ev in events))
        for source in sources:
            evs = [ev for ev in events if ev['source'] == source]
            valid = [ev for ev in evs if not ev['dnu']]
            print()
            print('%s: %i event(s)' % (sourceName(source), len(evs)))
            if len(valid) > 0:
                print('  First TOW: %.3f WNc %i' % (valid[0]['TOW'] / 1000.0, valid[0]['WNc']))
                print('  Last TOW:  %.3f WNc %i' % (valid[-1]['TOW'] / 1000.0, valid[-1]['WNc']))
            dnu = [ev for ev in evs if ev['dnu']]
            ooo = [ev for ev in evs if ev['out_of_order']]
            print('  Do-Not-Use TOW / WNc: %i' % len(dnu))
            for ev in dnu[:MAX_LISTED]:
                print('    ' + self.describe(ev))
            if len(dnu) > MAX_LISTED:
                print('    ... and %i more' % (len(dnu) - MAX_LISTED))
            print('  Out-of-order (not later than the previous event): %i' % len(ooo))
            for ev in ooo[:MAX_LISTED]:
                print('    ' + self.describe(ev))
                prev = ev['previous']
                print('      previous: ' + self.describe(prev))
                t, tp = self.eventTime(ev), self.eventTime(prev)
                if (t is not None) and (tp is not None):
                    print('      event times (TOW / 1000 + Offset - RxClkBias): %.9f, previous %.9f' % (t, tp))
            if len(ooo) > MAX_LISTED:
                print('    ... and %i more' % (len(ooo) - MAX_LISTED))
            weeks = sorted(set(ev['WNc'] for ev in valid))
            if len(weeks) > 1:
                print('  Warning: the events span %i weeks (WNc %i to %i). The TOW axis wraps at the week roll-over'
                      % (len(weeks), weeks[0], weeks[-1]))

        if len(events) == 0:
            print()
            print('No ExtEvent blocks found. Nothing to plot')
            return False

        # Plot
        import matplotlib
        matplotlib.use('Agg') # No display needed
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(11.69, 8.27)) # A4 landscape

        firstValidTOW = min((ev['TOW'] for ev in events if not ev['dnu']), default=0)
        dnuLabelled = False
        oooLabelled = False
        for source in sources:
            evs = [ev for ev in events if ev['source'] == source]
            normal = [ev for ev in evs if (not ev['dnu']) and (not ev['out_of_order'])]
            ax.scatter([ev['TOW'] / 1000.0 for ev in normal], [ev['count'] for ev in normal],
                       s=8, color=SOURCE_COLOURS.get(source, 'tab:gray'),
                       label='%s (%i events)' % (sourceName(source), len(evs)))

            ooo = [ev for ev in evs if ev['out_of_order']]
            if len(ooo) > 0:
                ax.scatter([ev['TOW'] / 1000.0 for ev in ooo], [ev['count'] for ev in ooo],
                           s=40, marker='D', color='tab:orange', zorder=3,
                           label=None if oooLabelled else 'Out-of-order (not later than the previous event)')
                oooLabelled = True

            # Do-Not-Use: plot at the TOW of the previous valid event from the same source
            xs, ys = [], []
            lastTOW = None
            for ev in evs:
                if ev['dnu']:
                    xs.append((lastTOW if lastTOW is not None else firstValidTOW) / 1000.0)
                    ys.append(ev['count'])
                else:
                    lastTOW = ev['TOW']
            if len(xs) > 0:
                ax.scatter(xs, ys, s=60, marker='x', color='tab:red', zorder=4,
                           label=None if dnuLabelled else 'Do-Not-Use TOW / WNc (plotted at the previous event TOW)')
                dnuLabelled = True

        ax.set_xlabel('Event TOW (s)')
        ax.set_ylabel('Event count')
        ax.set_title('SBF ExtEvent timing: ' + os.path.basename(self.filename))
        ax.ticklabel_format(axis='x', style='plain', useOffset=False)
        ax.grid(True, alpha=0.3)
        handles, labels = ax.get_legend_handles_labels()
        order = sorted(range(len(labels)), key=lambda i: (not labels[i].startswith(tuple(SOURCE_NAMES.values())), i)) # The sources first
        ax.legend([handles[i] for i in order], [labels[i] for i in order], loc='upper left')

        summary = []
        for source in sources:
            evs = [ev for ev in events if ev['source'] == source]
            summary.append('%s: %i events, %i out-of-order, %i Do-Not-Use' % (
                sourceName(source), len(evs), sum(1 for ev in evs if ev['out_of_order']),
                sum(1 for ev in evs if ev['dnu'])))
        ax.text(0.99, 0.01, '\n'.join(summary), transform=ax.transAxes, ha='right', va='bottom', fontsize=9,
                bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))

        fig.tight_layout()
        fig.savefig(self.plotFilename, format='pdf')
        plt.close(fig)

        print()
        print('Plot saved to:', self.plotFilename)
        return True


if __name__ == '__main__':

    import argparse

    parser = argparse.ArgumentParser(description='SparkFun SBF ExtEvent Plotter: plots the timing of the SBF ExtEvent events')
    parser.add_argument('logFile', metavar='logFile', type=str, help='The path to the SBF log file')
    parser.add_argument('-o', '--plotFile', required=False, type=str, default=None,
                        help='The path to the PDF plot. Default: logFile_ExtEvent.pdf')
    args = parser.parse_args()

    plotFile = args.plotFile
    if plotFile is None:
        plotFile = os.path.splitext(args.logFile)[0] + '_ExtEvent.pdf'

    plotter = SBF_ExtEvent_Plotter(args.logFile, plotFile)

    if not plotter.plotEvents():
        sys.exit(1)
