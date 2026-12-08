# Checks the integrity of GNSS log files

# Written by: Paul Clark and Claude
# Last update: December 8th, 2026

# Reads a GNSS log file and checks the integrity of:
#   u-blox UBX
#   Septentrio SBF
#   Unicore binary and Unicore ASCII
#   NMEA (including the Unicore NMEA extensions)
#   RTCM v3
# The protocols can be mixed in the same file.

# How it works:
#
# Each byte from the input file fi is processed according to the state machine.
# The first byte of each message identifies the protocol:
#   0xB5 : UBX
#   '$'  : NMEA - or SBF if the next byte is '@'
#   0xD3 : RTCM v3
#   0xAA : Unicore binary (0xAA 0x44 0xB5)
#   '#'  : Unicore ASCII
#
# For UBX messages:
# Sync Char 1: 0xB5
# Sync Char 2: 0x62
# Class byte
# ID byte
# Length: two bytes, little endian
# Payload: length bytes
# Checksum: two bytes (8-bit Fletcher, calculated from the Class byte to the end of the payload)
# E.g.:
# RXM_RAWX is class 0x02 ID 0x15
# NAV_PVT is class 0x01 ID 0x07
# The message names are listed in UBX_MESSAGE_NAMES
# Sync is lost when:
#   0x62 does not follow 0xB5
#   The checksum fails
#
# For SBF (Septentrio Binary Format) blocks:
# Sync: '$' '@'
# CRC: two bytes, little endian. CRC-CCITT (polynomial 0x1021, seed 0), calculated from the ID to the end of the block
# ID: two bytes, little endian. Bits 0-12 are the block number; bits 13-15 are the block revision
# Length: two bytes, little endian. The length of the entire block, including the 8 header bytes. Always a multiple of 4
# Body: length - 8 bytes
# E.g.:
# PVTGeodetic is block number 4007
# ReceiverTime is block number 5914
# Sync is lost when:
#   The length is less than 8, or is not a multiple of 4
#   The CRC fails
#
# For Unicore binary messages:
# Sync: 0xAA 0x44 0xB5
# Header: 24 bytes in total, including the three sync bytes
#   CPUIdle (1 byte), Message ID (2 bytes, little endian), Message Length (2 bytes, little endian), TimeRef, TimeStatus,
#   Week Number, Seconds of week (ms), Reserved, Version, Leap seconds, Output delay
# Data: Message Length bytes
# CRC: four bytes, little endian. 32-bit CRC (polynomial 0xEDB88320 reflected, seed 0), calculated from the first sync byte
#   to the end of the data
# E.g.:
# BESTNAV is message ID 2118
# OBSVM is message ID 12
# Sync is lost when:
#   0x44 0xB5 does not follow 0xAA
#   The CRC fails
#
# For Unicore ASCII messages:
# Starts with a '#'
# The message name - e.g. BESTNAVA - is followed by a ',', the rest of the header, a ';' and the data fields. The message name
#   must start with a letter and contain only letters and digits
# Followed by an '*'
# Then either:
#   An eight character 32-bit CRC (as above, calculated from the character after the # to the character before the *)
#   in ASCII hex. E.g. #VERSIONA ... *7432d4ed
# Or:
#   A two character NMEA-style checksum (the exclusive-OR of the characters before the *) in ASCII hex.
#   The UM980 sends some messages - e.g. #MODE - with a two character checksum which INCLUDES the '#'.
#   The checksum is accepted with or without the '#'. Checksums which include the '#' are counted and reported
# Ends with CR LF
# Sync is lost when:
#   The message length is excessive
#   A non-printable character is received before the '*'
#   The checksum is not 2 or 8 hex characters, or it fails
#   CR does not follow the checksum
#   LF does not follow CR
#
# For NMEA messages:
# Starts with a '$'
# The characters before the first ',' are the message type - e.g. GNGGA, PUBX, KSXT. The message type must start with a letter
#   and contain only letters and digits
# Message fields are comma-separated
# Followed by an '*'
# Then a two character checksum (the logical exclusive-OR of all characters between the $ and the * as ASCII hex)
#   Older UM980 firmware INCLUDES the '$' in the checksum - e.g. in its "$command,...,response: OK" replies.
#   The checksum is accepted with or without the '$'. Checksums which include the '$' are counted and reported.
#   (Accepting both means a corrupt sentence is slightly more likely to pass: 1 in 128, instead of 1 in 256)
# Ends with CR LF
# Sync is lost when:
#   The message length is excessive
#   A non-printable character is received before the '*'
#   The checksum fails
#   CR does not follow the checksum
#   LF does not follow CR
#
# For RTCM messages:
# Byte0 is 0xD3
# Byte1 contains 6 unused bits plus the 2 MS bits of the message length
# Byte2 contains the remainder of the message length
# Byte3 contains the first 8 bits of the message type
# Byte4 contains the last 4 bits of the message type and (optionally) the first 4 bits of the sub type
# Byte5 contains (optionally) the last 8 bits of the sub type
# Payload
# Checksum: three bytes CRC-24Q (calculated from Byte0 to the end of the payload, with seed 0)
# Sync is lost when:
#   The checksum fails
#
# This code will:
#   Rewind and re-sync if an error is found (sync is lost)
#   Create a repaired file if desired
#   Print any GNTXT messages if desired
#
# If sync is lost:
#   The state is set to sync_lost
#   sync_lost_at records the file byte at which sync was lost
#   resync_in_progress is set to True
#   The code attempts to resync - searching for the next valid message
#   Sync is re-established the next time a valid message is found. resync_in_progress is set to False
#
# Rewind:
#   If (e.g.) a UBX payload byte is dropped by the logging software,
#   the checksum bytes become misaligned and the checksum fails.
#   We do not know how many bytes were dropped...
#   If we attempt to re-sync immediately after the checksum failure
#   - without rewinding - the next valid message will also be discarded
#   as the first byte(s) of that message will already have been processed
#   when the checksum failure is detected.
#   Also, binary data (UBX, SBF, Unicore, RTCM) often contains bytes which look like
#   the start of a message (0xB5, '$', 0xD3, 0xAA or '#'). While re-syncing, the
#   length field of a false start can make the code swallow the valid messages which
#   follow it.
#   To avoid both, whenever a message fails (sync is lost), the code rewinds to the
#   byte after the start of that message - message_start_byte + 1 - and searches from
#   there. A valid message can never be skipped. Each rewind moves at least one byte
#   further through the file, so the code cannot get stuck.
#   If the file ends part way through a message, that is treated as a failure too:
#   the length of a false start can be much larger than the rest of the file.
#   Only the first failure of each sync loss is reported, and counts towards
#   maxRewinds. The false starts found while re-syncing are rewound silently.
#
# Repair:
#   This code can repair the file, copying only valid CRC-checked messages to the
#   repair file fo. When sync is lost and a rewind occurs, we need to rewind the
#   repair file to the start of the erroneous message, and overwrite it with
#   subsequent valid data.
#   rewind_repair_file_to contains the position of the end of the last valid
#   message written to the repair file. The repair file is rewound to here
#   during a rewind and re-sync.
#   The repair file is rewound and truncated before being closed, to discard any
#   possible partial message already copied to the file.
#   The repair file contains only the valid messages: any data between them is discarded.
#
# Not supported:
#   Unicore abbreviated ASCII: it has no CRC, so its integrity cannot be checked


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
import re

# SBF block names, from the SparkFun Septentrio GNSS library (src/sbfBlocks)
SBF_BLOCK_NAMES = {
    4000: 'MeasExtra', 4001: 'DOP', 4002: 'GALNav', 4003: 'GALAlm', 4004: 'GLONav', 4005: 'GLOAlm',
    4006: 'PVTCartesian', 4007: 'PVTGeodetic', 4012: 'SatVisibility', 4013: 'ChannelStatus', 4014: 'ReceiverStatus',
    4015: 'Commands', 4017: 'GPSRawCA', 4018: 'GPSRawL2C', 4019: 'GPSRawL5', 4020: 'GEORawL1', 4021: 'GEORawL5',
    4022: 'GALRawFNAV', 4023: 'GALRawINAV', 4024: 'GALRawCNAV', 4026: 'GLORawCA', 4027: 'MeasEpoch',
    4028: 'BaseVectorGeod', 4030: 'GALIon', 4031: 'GALUtc', 4032: 'GALGstGps', 4034: 'GALSARRLM', 4036: 'GLOTime',
    4037: 'ExtEventPVTCartesian', 4038: 'ExtEventPVTGeodetic', 4040: 'BBSamples', 4042: 'GPSCNav',
    4043: 'BaseVectorCart', 4044: 'PosCart', 4047: 'BDSRaw', 4049: 'RTCMDatum', 4052: 'PosLocal',
    4053: 'NTRIPClientStatus', 4058: 'IPStatus', 4059: 'DiskStatus', 4066: 'QZSRawL1CA', 4067: 'QZSRawL2C',
    4068: 'QZSRawL5', 4075: 'ASCIIIn', 4076: 'PVTSupport', 4079: 'PVTSupportA', 4081: 'BDSNav', 4082: 'QualityInd',
    4090: 'InputLink', 4091: 'OutputLink', 4092: 'RFStatus', 4093: 'NAVICRaw', 4094: 'PosProjected', 4095: 'QZSNav',
    4097: 'EncapsulatedOutput', 4103: 'RxMessage', 4105: 'DynDNSStatus', 4109: 'Meas3Ranges', 4110: 'Meas3CN0HiRes',
    4111: 'Meas3Doppler', 4112: 'Meas3PP', 4113: 'Meas3MP', 4116: 'QZSAlm', 4119: 'BDSAlm', 4120: 'BDSIon',
    4121: 'BDSUtc', 4122: 'NTRIPServerStatus', 4201: 'LBandTrackerStatus', 4204: 'LBandBeams', 4212: 'LBandRaw',
    4217: 'ExtEventBaseVectGeod', 4218: 'BDSRawB1C', 4219: 'BDSRawB2a', 4221: 'GPSRawL1C', 4227: 'QZSRawL1C',
    4228: 'QZSRawL1S', 4237: 'ExtEventAttEuler', 4238: 'P2PPStatus', 4242: 'BDSRawB2b', 4245: 'GALAuthStatus',
    4246: 'QZSRawL5S', 4251: 'BDSCNav1', 4252: 'BDSCNav2', 4253: 'BDSCNav3', 4254: 'NavICLNav', 4270: 'QZSRawL6D',
    4271: 'QZSRawL6E', 4272: 'NavCart', 4275: 'NavGeod', 5891: 'GPSNav', 5892: 'GPSAlm', 5893: 'GPSIon',
    5894: 'GPSUtc', 5896: 'GEONav', 5897: 'GEOAlm', 5902: 'ReceiverSetup', 5905: 'PosCovCartesian',
    5906: 'PosCovGeodetic', 5907: 'VelCovCartesian', 5908: 'VelCovGeodetic', 5911: 'xPPSOffset',
    5914: 'ReceiverTime', 5917: 'GEOServiceLevel', 5918: 'GEONetworkTime', 5919: 'DiffCorrIn', 5921: 'EndOfPVT',
    5922: 'EndOfMeas', 5924: 'ExtEvent', 5925: 'GEOMT00', 5926: 'GEOPRNMask', 5927: 'GEOFastCorr',
    5928: 'GEOIntegrity', 5929: 'GEOFastCorrDegr', 5930: 'GEODegrFactors', 5931: 'GEOIGPMask',
    5932: 'GEOLongTermCorr', 5933: 'GEOIonoDelay', 5934: 'GEOClockEphCovMatrix', 5936: 'Comment', 5938: 'AttEuler',
    5939: 'AttCovEuler', 5942: 'AuxAntPositions', 5943: 'EndOfAtt', 5949: 'BaseStation',
}

# Unicore message names, from the Unicore Reference Commands Manual For N4 High Precision Products V2 R1.1
UNICORE_MESSAGE_NAMES = {
    4: 'BDSION', 8: 'GPSION', 9: 'GALION', 12: 'OBSVM', 13: 'OBSVH', 19: 'GPSUTC', 20: 'GALUTC', 21: 'BD3ION',
    22: 'BD3UTC', 37: 'VERSION', 46: 'SPPNAV', 49: 'BASEPOS', 102: 'RECTIME', 106: 'GPSEPH', 107: 'GLOEPH',
    108: 'BDSEPH', 109: 'GALEPH', 138: 'OBSVMCMP', 139: 'OBSVHCMP', 142: 'ADRNAV', 173: 'SPPDOP', 176: 'BASEINFO',
    218: 'HWSTATUS', 220: 'AGC', 221: 'PTOBSINFO', 240: 'BESTNAVXYZ', 242: 'BESTNAVXYZH', 284: 'OBSVBASE',
    311: 'EVENTSLN', 312: 'EVENTFLAG', 509: 'RTKSTATUS', 510: 'RTCSTATUS', 511: 'JAMSTATUS', 512: 'AGNSSSTATUS',
    519: 'FREQJAMSTATUS', 520: 'MSPOS', 953: 'ADRDOP', 954: 'STADOP', 972: 'UNIHEADING', 1019: 'INFOPART1',
    1020: 'INFOPART2', 1021: 'PVTSLN', 1025: 'PPPDOP', 1026: 'PPPNAV', 1041: 'BESTSAT', 1042: 'SATELLITE',
    1331: 'UNIHEADING2', 2012: 'BDSUTC', 2115: 'SATECEF', 2116: 'SPPNAVH', 2117: 'ADRNAVH', 2118: 'BESTNAV',
    2119: 'BESTNAVH', 2120: 'SPPDOPH', 2121: 'ADRDOPH', 2122: 'STADOPH', 2124: 'SATSINFO', 2125: 'RTCMSTATUS',
    2302: 'PPPB2BINFO1', 2304: 'PPPB2BINFO2', 2306: 'PPPB2BINFO3', 2308: 'PPPB2BINFO4', 2310: 'PPPB2BINFO5',
    2312: 'PPPB2BINFO6', 2314: 'PPPB2BINFO7', 2318: 'TROPINFO', 2999: 'BD3EPH', 11276: 'AGRIC',
}

# UBX message names (Class, ID), from the SparkFun GNSS Protocol Analyzer (SparkFun_GNSS_HLA)
UBX_MESSAGE_NAMES = {
    (0x01, 0x01): 'NAV-POSECEF', (0x01, 0x02): 'NAV-POSLLH', (0x01, 0x03): 'NAV-STATUS', (0x01, 0x04): 'NAV-DOP',
    (0x01, 0x05): 'NAV-ATT', (0x01, 0x06): 'NAV-SOL', (0x01, 0x07): 'NAV-PVT', (0x01, 0x09): 'NAV-ODO',
    (0x01, 0x10): 'NAV-RESETODO', (0x01, 0x11): 'NAV-VELECEF', (0x01, 0x12): 'NAV-VELNED',
    (0x01, 0x13): 'NAV-HPPOSECEF', (0x01, 0x14): 'NAV-HPPOSLLH', (0x01, 0x17): 'NAV-PVAT',
    (0x01, 0x20): 'NAV-TIMEGPS', (0x01, 0x21): 'NAV-TIMEUTC', (0x01, 0x22): 'NAV-CLOCK', (0x01, 0x23): 'NAV-TIMEGLO',
    (0x01, 0x24): 'NAV-TIMEBDS', (0x01, 0x25): 'NAV-TIMEGAL', (0x01, 0x26): 'NAV-TIMELS',
    (0x01, 0x27): 'NAV-TIMEQZSS', (0x01, 0x28): 'NAV-NMI', (0x01, 0x30): 'NAV-SVINFO', (0x01, 0x31): 'NAV-DGPS',
    (0x01, 0x32): 'NAV-SBAS', (0x01, 0x34): 'NAV-ORB', (0x01, 0x35): 'NAV-SAT', (0x01, 0x36): 'NAV-COV',
    (0x01, 0x37): 'NAV-HNR', (0x01, 0x39): 'NAV-GEOFENCE', (0x01, 0x3B): 'NAV-SVIN', (0x01, 0x3C): 'NAV-RELPOSNED',
    (0x01, 0x3D): 'NAV-EELL', (0x01, 0x42): 'NAV-SLAS', (0x01, 0x43): 'NAV-SIG', (0x01, 0x60): 'NAV-AOPSTATUS',
    (0x01, 0x61): 'NAV-EOE', (0x01, 0x62): 'NAV-PL', (0x01, 0x63): 'NAV-TIMENAVIC', (0x01, 0x64): 'NAV-TIMETRUSTED',
    (0x02, 0x13): 'RXM-SFRBX', (0x02, 0x14): 'RXM-MEASX', (0x02, 0x15): 'RXM-RAWX', (0x02, 0x32): 'RXM-RTCM',
    (0x02, 0x33): 'RXM-SPARTN', (0x02, 0x34): 'RXM-COR', (0x02, 0x36): 'RXM-SPARTNKEY', (0x02, 0x41): 'RXM-PMREQ',
    (0x02, 0x59): 'RXM-RLM', (0x02, 0x72): 'RXM-PMP', (0x02, 0x73): 'RXM-QZSSL6', (0x02, 0x80): 'RXM-MEASD12',
    (0x02, 0x82): 'RXM-MEASC12', (0x02, 0x84): 'RXM-MEAS20', (0x02, 0x86): 'RXM-MEAS50', (0x04, 0x00): 'INF-ERROR',
    (0x04, 0x01): 'INF-WARNING', (0x04, 0x02): 'INF-NOTICE', (0x04, 0x03): 'INF-TEST', (0x04, 0x04): 'INF-DEBUG',
    (0x05, 0x00): 'ACK-NACK', (0x05, 0x01): 'ACK-ACK', (0x06, 0x00): 'CFG-PRT', (0x06, 0x01): 'CFG-MSG',
    (0x06, 0x02): 'CFG-INF', (0x06, 0x04): 'CFG-RST', (0x06, 0x06): 'CFG-DAT', (0x06, 0x08): 'CFG-RATE',
    (0x06, 0x09): 'CFG-CFG', (0x06, 0x13): 'CFG-ANT', (0x06, 0x16): 'CFG-SBAS', (0x06, 0x17): 'CFG-NMEA',
    (0x06, 0x1B): 'CFG-USB', (0x06, 0x1E): 'CFG-ODO', (0x06, 0x23): 'CFG-NAVX5', (0x06, 0x24): 'CFG-NAV5',
    (0x06, 0x31): 'CFG-TP5', (0x06, 0x34): 'CFG-RINV', (0x06, 0x39): 'CFG-ITFM', (0x06, 0x3B): 'CFG-PM2',
    (0x06, 0x3E): 'CFG-GNSS', (0x06, 0x47): 'CFG-LOGFILTER', (0x06, 0x4C): 'CFG-ESFA', (0x06, 0x4D): 'CFG-ESFG',
    (0x06, 0x56): 'CFG-ESFALG', (0x06, 0x57): 'CFG-PWR', (0x06, 0x5C): 'CFG-HNR', (0x06, 0x69): 'CFG-GEOFENCE',
    (0x06, 0x70): 'CFG-DGNSS', (0x06, 0x71): 'CFG-TMODE3', (0x06, 0x86): 'CFG-PMS', (0x06, 0x8A): 'CFG-VALSET',
    (0x06, 0x8B): 'CFG-VALGET', (0x06, 0x8C): 'CFG-VALDEL', (0x06, 0x93): 'CFG-BATCH', (0x0A, 0x02): 'MON-IO',
    (0x0A, 0x04): 'MON-VER', (0x0A, 0x06): 'MON-MSGPP', (0x0A, 0x07): 'MON-RXBUF', (0x0A, 0x08): 'MON-TXBUF',
    (0x0A, 0x09): 'MON-HW', (0x0A, 0x0B): 'MON-HW2', (0x0A, 0x0E): 'MON-TEMP', (0x0A, 0x21): 'MON-RXR',
    (0x0A, 0x27): 'MON-PATCH', (0x0A, 0x28): 'MON-GNSS', (0x0A, 0x2B): 'MON-PT2', (0x0A, 0x2E): 'MON-SMGR',
    (0x0A, 0x31): 'MON-SPAN', (0x0A, 0x35): 'MON-PMP', (0x0A, 0x36): 'MON-COMMS', (0x0A, 0x37): 'MON-HW3',
    (0x0A, 0x38): 'MON-RF', (0x0A, 0x39): 'MON-SYS', (0x0D, 0x01): 'TIM-TP', (0x0D, 0x03): 'TIM-TM2',
    (0x0D, 0x04): 'TIM-SVIN', (0x0D, 0x05): 'TIM-SYNC', (0x0D, 0x06): 'TIM-VRFY', (0x0D, 0x11): 'TIM-DOSC',
    (0x0D, 0x12): 'TIM-TOS', (0x0D, 0x13): 'TIM-SMEAS', (0x0D, 0x15): 'TIM-VCOCAL', (0x0D, 0x16): 'TIM-FCHG',
    (0x0D, 0x17): 'TIM-HOC', (0x10, 0x02): 'ESF-MEAS', (0x10, 0x03): 'ESF-RAW', (0x10, 0x10): 'ESF-STATUS',
    (0x10, 0x13): 'ESF-RESETALG', (0x10, 0x14): 'ESF-ALG', (0x10, 0x15): 'ESF-INS', (0x13, 0x00): 'MGA-GPS',
    (0x13, 0x02): 'MGA-GAL', (0x13, 0x03): 'MGA-BDS', (0x13, 0x05): 'MGA-QZSS', (0x13, 0x06): 'MGA-GLO',
    (0x13, 0x20): 'MGA-ANO', (0x13, 0x21): 'MGA-FLASH', (0x13, 0x40): 'MGA-INI', (0x13, 0x60): 'MGA-ACK',
    (0x13, 0x80): 'MGA-DBD', (0x21, 0x03): 'LOG-ERASE', (0x21, 0x04): 'LOG-STRING', (0x21, 0x07): 'LOG-CREATE',
    (0x21, 0x08): 'LOG-INFO', (0x21, 0x09): 'LOG-RETRIEVE', (0x21, 0x0B): 'LOG-RETRIEVEPOS',
    (0x21, 0x0D): 'LOG-RETRIEVESTRING', (0x21, 0x0E): 'LOG-FINDTIME', (0x21, 0x0F): 'LOG-RETRIEVEPOSEXTRA',
    (0x27, 0x01): 'SEC-SIGN', (0x27, 0x03): 'SEC-UNIQID', (0x27, 0x04): 'SEC-ECSIGN', (0x27, 0x05): 'SEC-SESSID',
    (0x27, 0x09): 'SEC-SIG', (0x27, 0x0A): 'SEC-OSNMA', (0x27, 0x10): 'SEC-SIGLOG', (0x28, 0x00): 'HNR-PVT',
    (0x28, 0x01): 'HNR-ATT', (0x28, 0x02): 'HNR-INS', (0x29, 0x01): 'NAV2-POSECEF', (0x29, 0x02): 'NAV2-POSLLH',
    (0x29, 0x03): 'NAV2-STATUS', (0x29, 0x04): 'NAV2-DOP', (0x29, 0x07): 'NAV2-PVT', (0x29, 0x09): 'NAV2-ODO',
    (0x29, 0x11): 'NAV2-VELECEF', (0x29, 0x12): 'NAV2-VELNED', (0x29, 0x17): 'NAV2-PVAT',
    (0x29, 0x20): 'NAV2-TIMEGPS', (0x29, 0x21): 'NAV2-TIMEUTC', (0x29, 0x22): 'NAV2-CLOCK',
    (0x29, 0x23): 'NAV2-TIMEGLO', (0x29, 0x24): 'NAV2-TIMEBDS', (0x29, 0x25): 'NAV2-TIMEGAL',
    (0x29, 0x26): 'NAV2-TIMELS', (0x29, 0x27): 'NAV2-TIMEQZSS', (0x29, 0x31): 'NAV2-DGPS', (0x29, 0x32): 'NAV2-SBAS',
    (0x29, 0x35): 'NAV2-SAT', (0x29, 0x36): 'NAV2-COV', (0x29, 0x3B): 'NAV2-SVIN', (0x29, 0x3D): 'NAV2-EELL',
    (0x29, 0x42): 'NAV2-SLAS', (0x29, 0x43): 'NAV2-SIG', (0x29, 0x61): 'NAV2-EOE', (0x29, 0x63): 'NAV2-TIMENAVIC',
}

# NMEA sentence names. Standard sentences are looked up by their sentence formatter (the name without the two-character
# talker ID, e.g. GGA for GNGGA); proprietary and other sentences by their full name. From the NMEA 0183 standard, the
# mosaic-G5 Reference Guide (Appendix C) and the Unicore Reference Commands Manual (Chapter 7)
NMEA_MESSAGE_NAMES = {
    'ALM': 'GPS Almanac Data', 'DTM': 'Datum Reference', 'GBS': 'GNSS Satellite Fault Detection',
    'GFA': 'GNSS Fix Accuracy and Integrity', 'GGA': 'Global Positioning System Fix Data',
    'GGQ': 'Leica Real-Time Position with CQ', 'GLL': 'Geographic Position - Latitude/Longitude',
    'GNS': 'GNSS Fix Data', 'GRS': 'GNSS Range Residuals', 'GSA': 'GNSS DOP and Active Satellites',
    'GST': 'GNSS Pseudorange Error Statistics', 'GSV': 'GNSS Satellites in View', 'HDT': 'Heading, True',
    'RMC': 'Recommended Minimum Specific GNSS Data', 'ROT': 'Rate of Turn', 'THS': 'True Heading and Status',
    'TXT': 'Text Transmission', 'VTG': 'Course Over Ground and Ground Speed', 'ZDA': 'Time and Date',
    'GGAH': 'Global Positioning System Fix Data (Slave Antenna)', 'GLLH': 'Geographic Position (Slave Antenna)',
    'GNSH': 'GNSS Fix Data (Slave Antenna)', 'GRSH': 'GNSS Range Residuals (Slave Antenna)',
    'GSAH': 'GNSS DOP and Active Satellites (Slave Antenna)',
    'GSTH': 'GNSS Pseudorange Error Statistics (Slave Antenna)', 'GSVH': 'GNSS Satellites in View (Slave Antenna)',
    'RMCH': 'Recommended Minimum Specific GNSS Data (Slave Antenna)',
    'VTGH': 'Course over Ground and Ground Speed (Slave Antenna)', 'THS2': 'True Heading and Status (Unicore)',
    'HPR': 'Attitude Parameters (Unicore)', 'HPR2': 'Attitude Parameters (Unicore)',
    'TRA2': 'Heading, Pitch & Roll Information (Unicore)', 'KSXT': 'Positioning and Heading Data (Unicore)',
    'command': 'Command Reply (Unicore)', 'PSSN,HRP': 'Heading, Roll, Pitch (Septentrio)',
    'PSSN,RBD': 'Rover-Base Direction (Septentrio)', 'PSSN,RBP': 'Rover-Base Position (Septentrio)',
    'PSSN,RBV': 'Rover-Base Velocity (Septentrio)',
    'PSSN,TFM': 'Used RTCM Coordinate Transformation Messages (Septentrio)',
    'PTNL,AVR': 'Trimble Navigation proprietary AVR', 'PTNL,GGK': 'Trimble Navigation proprietary GGK',
    'PUBX,00': 'Lat/Long Position Data (u-blox)', 'PUBX,03': 'Satellite Status (u-blox)',
    'PUBX,04': 'Time of Day and Clock Information (u-blox)',
}

# RTCM v3 message names, from pyrtcm (https://github.com/semuconsulting/pyrtcm, BSD 3-Clause License)
RTCM_MESSAGE_NAMES = {
    '1001': 'GPS L1-Only RTK Observables', '1002': 'GPS Extended L1-Only RTK Observables',
    '1003': 'GPS L1&L2 RTK Observables', '1004': 'GPS Extended L1&L2 RTK Observables',
    '1005': 'Stationary RTK Reference Station ARP',
    '1006': 'Stationary RTK Reference Station ARP with Antenna Height', '1007': 'Antenna Descriptor',
    '1008': 'Antenna Descriptor & Serial Number', '1009': 'GLONASS L1-Only RTK Observables',
    '1010': 'GLONASS Extended L1-Only RTK Observables', '1011': 'GLONASS L1&L2 RTK Observables',
    '1012': 'GLONASS Extended L1&L2 RTK Observables', '1013': 'System Parameters',
    '1014': 'Network Auxiliary Station Data', '1015': 'GPS Ionospheric Correction Differences',
    '1016': 'GPS Geometric Correction Differences',
    '1017': 'GPS Combined Geometric and Ionospheric Correction Differences',
    '1018': 'RESERVED for Alternative Ionospheric Correction Difference Message', '1019': 'GPS Ephemerides',
    '1020': 'GLONASS Ephemerides', '1021': 'Helmert / Abridged Molodenski Transformation Parameters',
    '1022': 'Molodenski-Badekas Transformation Parameters', '1023': 'Residuals, Ellipsoidal Grid Representation',
    '1024': 'Residuals, Plane Grid Representation',
    '1025': 'Projection Parameters, Projection Types other than Lambert Conic Conformal (2 SP) and Oblique Mercator',
    '1026': 'Projection Parameters, Projection Type LCC2SP (Lambert Conic Conformal (2 SP))',
    '1027': 'Projection Parameters, Projection Type OM (Oblique Mercator)',
    '1028': '(Reserved for Global to Plate-Fixed Transformation)', '1029': 'Unicode Text String',
    '1030': 'GPS Network RTK Residual Message', '1031': 'GLONASS Network RTK Residual Message',
    '1032': 'Physical Reference Station Position Message', '1033': 'Receiver and Antenna Descriptors',
    '1034': 'GPS Network FKP Gradient', '1035': 'GLONASS Network FKP Gradient',
    '1037': 'GLONASS Ionospheric Correction Differences', '1038': 'GLONASS Geometric Correction Differences',
    '1039': 'GLONASS Combined Geometric and Ionospheric Correction Differences', '1041': 'NavIC/IRNSS Ephemerides',
    '1042': 'Beidou Ephemerides', '1044': 'QZSS Ephemerides', '1045': 'Galileo F/NAV Ephemerides',
    '1046': 'Galileo I/NAV Ephemerides', '1057': 'GPS SSR Orbit Correction', '1058': 'GPS SSR Clock Correction',
    '1059': 'GPS SSR Code Bias', '1060': 'GPS SSR Combined Orbit and Clock Corrections', '1061': 'GPS SSR URA',
    '1062': 'GPS SSR High Rate Clock Correction', '1063': 'GLONASS SSR Orbit Correction',
    '1064': 'GLONASS SSR Clock Correction', '1065': 'GLONASS SSR Code Bias',
    '1066': 'GLONASS SSR Combined Orbit and Clock Correction', '1067': 'GLONASS SSR URA',
    '1068': 'GLONASS SSR High Rate Clock Correction', '1070': 'Reserved MSM', '1071': 'GPS MSM1', '1072': 'GPS MSM2',
    '1073': 'GPS MSM3', '1074': 'GPS MSM4', '1075': 'GPS MSM5', '1076': 'GPS MSM6', '1077': 'GPS MSM7',
    '1078': 'Reserved MSM', '1079': 'Reserved MSM', '1080': 'Reserved MSM', '1081': 'GLONASS MSM1',
    '1082': 'GLONASS MSM2', '1083': 'GLONASS MSM3', '1084': 'GLONASS MSM4', '1085': 'GLONASS MSM5',
    '1086': 'GLONASS MSM6', '1087': 'GLONASS MSM7', '1088': 'Reserved MSM', '1089': 'Reserved MSM',
    '1090': 'Reserved MSM', '1091': 'GALILEO MSM1', '1092': 'GALILEO MSM2', '1093': 'GALILEO MSM3',
    '1094': 'GALILEO MSM4', '1095': 'GALILEO MSM5', '1096': 'GALILEO MSM6', '1097': 'GALILEO MSM7',
    '1098': 'Reserved MSM', '1099': 'Reserved MSM', '1100': 'Reserved MSM', '1101': 'SBAS MSM1', '1102': 'SBAS MSM2',
    '1103': 'SBAS MSM3', '1104': 'SBAS MSM4', '1105': 'SBAS MSM5', '1106': 'SBAS MSM6', '1107': 'SBAS MSM7',
    '1108': 'Reserved MSM', '1109': 'Reserved MSM', '1110': 'Reserved MSM', '1111': 'QZSS MSM1', '1112': 'QZSS MSM2',
    '1113': 'QZSS MSM3', '1114': 'QZSS MSM4', '1115': 'QZSS MSM5', '1116': 'QZSS MSM6', '1117': 'QZSS MSM7',
    '1118': 'Reserved MSM', '1119': 'Reserved MSM', '1120': 'Reserved MSM', '1121': 'BeiDou MSM1',
    '1122': 'BeiDou MSM2', '1123': 'BeiDou MSM3', '1124': 'BeiDou MSM4', '1125': 'BeiDou MSM5',
    '1126': 'BeiDou MSM6', '1127': 'BeiDou MSM7', '1128': 'Reserved MSM', '1129': 'Reserved MSM',
    '1130': 'Reserved MSM', '1131': 'NavIC/IRNSS MSM1', '1132': 'NavIC/IRNSS MSM2', '1133': 'NavIC/IRNSS MSM3',
    '1134': 'NavIC/IRNSS MSM4', '1135': 'NavIC/IRNSS MSM5', '1136': 'NavIC/IRNSS MSM6', '1137': 'NavIC/IRNSS MSM7',
    '1230': 'GLONASS L1 and L2 Code-Phase Biases', '1240': 'SSR Galileo Orbit Correction',
    '1241': 'SSR Galileo Clock Correction', '1242': 'SSR Galileo Code Bias',
    '1243': 'SSR Galileo Combined Orbit and Clock Corrections', '1244': 'SSR Galileo URA',
    '1245': 'SSR Galileo High Rate Clock Correction', '1246': 'SSR QZSS Orbit Correction',
    '1247': 'SSR QZSS Clock Correction', '1248': 'SSR QZSS Code Bias',
    '1249': 'SSR QZSS Combined Orbit and Clock Corrections', '1250': 'SSR QZSS URA',
    '1251': 'SSR QZSS High Rate Clock Correction', '1252': 'SSR SBAS Orbit Correction',
    '1253': 'SSR SBAS Clock Correction', '1254': 'SSR SBAS Code Bias',
    '1255': 'SSR SBAS Combined Orbit and Clock Corrections', '1256': 'SSR SBAS URA',
    '1257': 'SSR SBAS High Rate Clock Correction', '1258': 'SSR BDS Orbit Correction',
    '1259': 'SSR BDS Clock Correction', '1260': 'SSR BDS Code Bias',
    '1261': 'SSR BDS Combined Orbit and Clock Corrections', '1262': 'SSR BDS URA',
    '1263': 'SSR BDS High Rate Clock Correction', '1264': 'SSR Ionosphere VTEC Spherical Harmonics',
    '1300': 'Service CRS', '1301': 'Parameter Transformation 15', '1302': 'RTCM CRS', '1303': 'Beidou RTK Residuals',
    '1304': 'Galileo RTK Residuals', '1305': 'QZSS RTK Residuals', '4076_021': 'GPS SSR Orbit Correction',
    '4076_022': 'GPS SSR Clock Correction', '4076_023': 'GPS SSR Combined Orbit and Clock Correction',
    '4076_024': 'GPS SSR High Rate Clock Correction', '4076_025': 'GPS SSR Code Bias',
    '4076_026': 'GPS SSR Phase Bias', '4076_027': 'GPS SSR URA', '4076_041': 'GLONASS SSR OrBIT,  Correction',
    '4076_042': 'GLONASS SSR Clock Correction', '4076_043': 'GLONASS SSR Combined Orbit and Clock Correction',
    '4076_044': 'GLONASS SSR High Rate Clock Correction', '4076_045': 'GLONASS SSR Code Bias',
    '4076_046': 'GLONASS SSR Phase Bias', '4076_047': 'GLONASS SSR URA',
    '4076_061': 'Galileo SSR OrBIT,  Correction', '4076_062': 'Galileo SSR Clock Correction',
    '4076_063': 'Galileo SSR Combined Orbit and Clock Correction',
    '4076_064': 'Galileo SSR High Rate Clock Correction', '4076_065': 'Galileo SSR Code Bias',
    '4076_066': 'Galileo SSR Phase Bias', '4076_067': 'Galileo SSR URA', '4076_081': 'QZSS SSR OrBIT,  Correction',
    '4076_082': 'QZSS SSR Clock Correction', '4076_083': 'QZSS SSR Combined Orbit and Clock Correction',
    '4076_084': 'QZSS SSR High Rate Clock Correction', '4076_085': 'QZSS SSR Code Bias',
    '4076_086': 'QZSS SSR Phase Bias', '4076_087': 'QZSS SSR URA', '4076_101': 'BeiDou SSR OrBIT,  Correction',
    '4076_102': 'BeiDou SSR Clock Correction', '4076_103': 'BeiDou SSR Combined Orbit and Clock Correction',
    '4076_104': 'BeiDou SSR High Rate Clock Correction', '4076_105': 'BeiDou SSR Code Bias',
    '4076_106': 'BeiDou SSR Phase Bias', '4076_107': 'BeiDou SSR URA', '4076_121': 'SBAS SSR OrBIT,  Correction',
    '4076_122': 'SBAS SSR Clock Correction', '4076_123': 'SBAS SSR Combined Orbit and Clock Correction',
    '4076_124': 'SBAS SSR High Rate Clock Correction', '4076_125': 'SBAS SSR Code Bias',
    '4076_126': 'SBAS SSR Phase Bias', '4076_127': 'SBAS SSR URA',
    '4076_201': 'GNSS SSR Ionosphere VTEC Spherical Harmonics',
    # u-blox proprietary (not in pyrtcm)
    '4072': 'u-blox Proprietary', '4072_0': 'u-blox Reference Station PVT', '4072_1': 'u-blox Additional Reference Station Information',
}

# The protocols, in the order they are reported
PROTOCOLS = ['UBX', 'SBF', 'Unicore binary', 'Unicore ASCII', 'NMEA', 'RTCM']


def _make_crc32_table():
    """The Unicore 32-bit CRC table: polynomial 0xEDB88320 (reflected)"""
    table = []
    for i in range(256):
        crc = i
        for j in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xEDB88320
            else:
                crc >>= 1
        table.append(crc)
    return table


def _make_crc16_table():
    """The SBF CRC-CCITT table: polynomial 0x1021"""
    table = []
    for i in range(256):
        crc = i << 8
        for j in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
        table.append(crc)
    return table


CRC32_TABLE = _make_crc32_table()
CRC16_TABLE = _make_crc16_table()


class GNSS_Log_Integrity_Checker():

    def __init__(self, logFile:str = None, repairFile:str = None, printGNTXT:bool = False, maxRewinds:int = 100):
        self.filename = logFile
        self.repairFilename = repairFile
        self.printGNTXT = printGNTXT
        self.max_rewinds = maxRewinds # Abort after this many rewinds

    def setFilename(self, logFile:str):
        self.filename = logFile

    def setRepairFilename(self, repairFile:str):
        self.repairFilename = repairFile

    def setPrintGNTXT(self, printGNTXT:bool):
        self.printGNTXT = printGNTXT

    def setMaxRewinds(self, maxRewinds:int):
        self.max_rewinds = maxRewinds

    # Add byte to checksums sum1 and sum2
    def csum(self, byte, sum1, sum2):
        sum1 = sum1 + byte
        sum2 = sum2 + sum1
        sum1 = sum1 & 0xFF
        sum2 = sum2 & 0xFF
        return sum1,sum2

    # Add byte to CRC-24Q (RTCM) checksum
    def crc24q(self, byte, sum):
        crc = sum # Seed is 0

        crc ^= byte << 16 # XOR-in incoming

        for i in range(8):
            crc <<= 1
            if (crc & 0x1000000):
                # CRC-24Q Polynomial:
                # gi = 1 for i = 0, 1, 3, 4, 5, 6, 7, 10, 11, 14, 17, 18, 23, 24
                # 0b 1 1000 0110 0100 1100 1111 1011
                crc ^= 0x1864CFB # CRC-24Q

        return crc & 0xFFFFFF

    # Add byte to the SBF CRC-CCITT (polynomial 0x1021, seed 0)
    def crc16ccitt(self, byte, crc):
        return ((crc << 8) & 0xFFFF) ^ CRC16_TABLE[((crc >> 8) ^ byte) & 0xFF]

    # Add byte to the Unicore 32-bit CRC (polynomial 0xEDB88320 reflected, seed 0)
    def crc32unicore(self, byte, crc):
        return CRC32_TABLE[(crc ^ byte) & 0xFF] ^ (crc >> 8)

    # The NMEA message type: the name and its description, e.g. 'GNGGA Global Positioning System Fix Data'
    # Proprietary sentences (PSSN, PTNL, PUBX) include their second field, e.g. 'PSSN,HRP Heading, Roll, Pitch (Septentrio)'
    def nmeaMessageType(self, name, field2):
        if (name in ('PSSN', 'PTNL', 'PUBX')) and (len(field2) > 0):
            name = name + ',' + field2
        if name in NMEA_MESSAGE_NAMES: # Proprietary and other sentences: look up the full name
            description = NMEA_MESSAGE_NAMES[name]
        elif (len(name) >= 5) and (name[0] != 'P'): # Standard sentences: look up the sentence formatter, without the talker ID
            description = NMEA_MESSAGE_NAMES.get(name[2:], '(unknown)')
        else:
            description = '(unknown)'
        return name + ' ' + description

    # The RTCM message type: the number and its name, e.g. '1005 Stationary RTK Reference Station ARP'
    def rtcmMessageType(self, message_type):
        key = message_type.lstrip('0') # e.g. '1005', '4072_0' or '4076_021'
        if key in RTCM_MESSAGE_NAMES:
            return message_type + ' ' + RTCM_MESSAGE_NAMES[key]
        key = key.split('_')[0] # Look up the message number without the sub-type
        return message_type + ' ' + RTCM_MESSAGE_NAMES.get(key, '(unknown)')

    # Convert a value to ASCII hex characters (upper case)
    def hexChars(self, value, digits):
        return [ord(ch) for ch in ('%0*X' % (digits, value))]


    def checkIntegrity(self):

        print('GNSS Log Integrity Checker')
        print()

        if self.filename is None:
            raise Exception('Invalid file!')

        print('Processing',self.filename)
        print()
        filesize = os.path.getsize(self.filename) # Record the file size

        # Try to open file for reading
        try:
            fi = open(self.filename,"rb")
        except:
            raise Exception('Invalid file!')

        # Try to open repair file for writing
        fo = None
        if (self.repairFilename is not None):
            try:
                fo = open(self.repairFilename,"wb")
            except:
                fi.close()
                raise Exception('Could not open repair file!')

        processed = -1 # The number of bytes processed
        messages = {} # The collected message types: messages[protocol][message_type] = count
        longest = {} # The length of the longest valid message: longest[protocol] = length
        valid_messages = 0 # The total number of valid messages
        keepGoing = True

        # Sync 'state machine'
        looking_for_sync            = 0 # Looking for UBX 0xB5, NMEA / SBF '$', RTCM 0xD3, Unicore 0xAA or Unicore '#'
        looking_for_62              = 1 # Looking for UBX 0x62 header byte
        looking_for_class           = 2 # Looking for UBX class byte
        looking_for_ID              = 3 # Looking for UBX ID byte
        looking_for_length_LSB      = 4 # Looking for UBX length bytes
        looking_for_length_MSB      = 5
        processing_UBX_payload      = 6 # Processing the UBX payload. Keep going until length bytes have been processed
        looking_for_checksum_A      = 7 # Looking for UBX checksum bytes
        looking_for_checksum_B      = 8
        sync_lost                   = 9 # Go into this state if sync is lost (bad checksum etc.)
        looking_for_asterix         = 10 # Looking for NMEA '*'
        looking_for_csum1           = 11 # Looking for NMEA checksum bytes
        looking_for_csum2           = 12
        looking_for_term1           = 13 # Looking for NMEA terminating bytes (CR and LF)
        looking_for_term2           = 14
        looking_for_RTCM_len1       = 15 # Looking for RTCM length byte (2 MS bits)
        looking_for_RTCM_len2       = 16 # Looking for RTCM length byte (8 LS bits)
        looking_for_RTCM_type1      = 17 # Looking for RTCM Type byte (8 MS bits, first byte of the payload)
        looking_for_RTCM_type2      = 18 # Looking for RTCM Type byte (4 LS bits, second byte of the payload)
        looking_for_RTCM_subtype    = 19 # Looking for RTCM Sub-Type byte (8 LS bits, third byte of the payload)
        processing_RTCM_payload     = 20 # Processing RTCM payload bytes
        looking_for_RTCM_csum1      = 21 # Looking for the first 8 bits of the CRC-24Q checksum
        looking_for_RTCM_csum2      = 22 # Looking for the second 8 bits of the CRC-24Q checksum
        looking_for_RTCM_csum3      = 23 # Looking for the third 8 bits of the CRC-24Q checksum
        looking_for_at_or_NMEA      = 24 # '$' received. Looking for SBF '@' or the first NMEA character
        looking_for_SBF_CRC1        = 25 # Looking for the SBF CRC bytes
        looking_for_SBF_CRC2        = 26
        looking_for_SBF_ID1         = 27 # Looking for the SBF ID bytes
        looking_for_SBF_ID2         = 28
        looking_for_SBF_length1     = 29 # Looking for the SBF length bytes
        looking_for_SBF_length2     = 30
        processing_SBF_body         = 31 # Processing the SBF block body. Keep going until length - 8 bytes have been processed
        looking_for_UC_44           = 32 # Looking for the Unicore binary second sync byte (0x44)
        looking_for_UC_B5           = 33 # Looking for the Unicore binary third sync byte (0xB5)
        processing_UC_header        = 34 # Processing the rest of the 24-byte Unicore binary header
        processing_UC_data          = 35 # Processing the Unicore binary data. Keep going until Message Length bytes have been processed
        looking_for_UC_CRC          = 36 # Looking for the four Unicore binary CRC bytes
        looking_for_UC_asterix      = 37 # Looking for the Unicore ASCII '*'
        looking_for_UC_CRC_chars    = 38 # Looking for the Unicore ASCII CRC / checksum characters (8 or 2) and the CR
        looking_for_UC_term1        = 39 # Looking for the Unicore ASCII terminating bytes (CR and LF)
        looking_for_UC_term2        = 40

        state = sync_lost # Initialize the state machine
        protocol = None # The protocol of the message being processed

        # Storage for UBX messages
        ubx_length = 0
        ubx_class = 0
        ubx_ID = 0
        ubx_checksum_A = 0
        ubx_checksum_B = 0
        ubx_expected_checksum_A = 0
        ubx_expected_checksum_B = 0

        # Storage for NMEA messages
        nmea_length = 0
        nmea_char_1 = 0 # e.g. G
        nmea_char_2 = 0 # e.g. P
        nmea_char_3 = 0 # e.g. G
        nmea_char_4 = 0 # e.g. G
        nmea_char_5 = 0 # e.g. A
        nmea_csum = 0
        nmea_csum1 = 0
        nmea_csum2 = 0
        nmea_expected_csum1 = 0
        nmea_expected_csum2 = 0
        nmea_name = '' # The NMEA message name: the characters before the first ','
        nmea_name_done = False
        nmea_field2 = '' # The second field: the sentence type of a proprietary sentence (e.g. HRP in $PSSN,HRP)
        nmea_field2_done = False
        nmea_alternate_csum1 = 0 # The checksum including the '$' (older UM980 firmware)
        nmea_alternate_csum2 = 0
        nmea_string = None

        # Storage for RTCM messages
        rtcm_length = 0
        rtcm_type = 0
        rtcm_subtype = 0
        rtcm_expected_csum = 0
        rtcm_actual_csum = 0

        # Storage for SBF blocks
        sbf_crc = 0 # The CRC from the block header
        sbf_expected_crc = 0 # The CRC calculated from the ID to the end of the block
        sbf_ID = 0
        sbf_length = 0
        sbf_remaining = 0

        # Storage for Unicore binary messages
        uc_header_bytes = 0 # The number of header bytes received (including the three sync bytes)
        uc_ID = 0
        uc_length = 0
        uc_remaining = 0
        uc_expected_crc = 0
        uc_crc = 0
        uc_crc_bytes = 0

        # Storage for Unicore ASCII messages
        uc_ascii_length = 0
        uc_ascii_name = ''
        uc_ascii_name_done = False
        uc_ascii_crc_chars = [] # The received CRC / checksum characters
        uc_ascii_xor = 0 # The NMEA-style checksum: the exclusive-OR of the characters between the # and the *
        start_char_in_checksum = {} # The number of messages whose checksum includes the '$' or '#': start_char_in_checksum[protocol]
        checksum_includes_start = False # True if the current message's checksum includes the '$' or '#'

        message_type = ''
        message_length = 0 # The length of the message being processed (for the longest message statistics)

        max_nmea_len = 256 # Maximum length for an NMEA message: use this to detect if we have lost sync while receiving an NMEA message
        max_uc_ascii_len = 65536 # Maximum length for a Unicore ASCII message
        sync_lost_at = 0 # Record where we lost sync
        rewind_attempts = 0 # Keep a note of how many times sync has been lost and a rewind attempted
        resyncs = 0 # Record the number of successful resyncs
        resync_in_progress = True # Flag to indicate if a resync is in progress. True at the start: discard anything before the first valid message
        message_start_byte = 0 # Record where the latest message started (for resync reporting)

        rewind_repair_file_to = 0 # Keep a note of where to rewind the repair file to if sync is lost
        repaired_file_bytes = 0 # Keep a note of how many bytes have been written to the repair file

        def is_printable(byte):
            return (byte >= 0x20) and (byte <= 0x7E)

        def is_valid_name_char(byte, first):
            # Message names (e.g. GNGGA, PUBX, KSXT, command, VERSION, BESTNAVA) start with a letter and contain only
            # letters and digits. This rejects false starts: e.g. a stray '$' or '#' in front of a valid message
            is_letter = ((byte >= 0x41) and (byte <= 0x5A)) or ((byte >= 0x61) and (byte <= 0x7A))
            is_digit = (byte >= 0x30) and (byte <= 0x39)
            return is_letter or (is_digit and not first)

        try:
            while keepGoing:

                # Read one byte from the file
                fileBytes = fi.read(1)
                if (len(fileBytes) == 0):
                    print('ERROR: Read zero bytes. End of file?! Or zero file size?!')
                    raise Exception('End of file?! Or zero file size?!')
                c = fileBytes[0]

                processed = processed + 1 # Keep a record of how many bytes have been read and processed

                # Write the byte to the repair file if desired
                if fo:
                    fo.write(fileBytes)
                    repaired_file_bytes = repaired_file_bytes + 1

                lost_reason = None # Set this to the reason if sync is lost
                message_valid = False # Set this to True when a valid message has been received

                # Process each byte through the state machine
                if (state == looking_for_sync) or (state == sync_lost):
                    if (c == 0xB5): # Have we found UBX Sync Char 1 (0xB5)?
                        state = looking_for_62 # Now look for Sync Char 2 (0x62)
                        protocol = 'UBX'
                        message_start_byte = processed # Record the message start byte for resync reporting
                    elif (c == 0x24): # Have we found a '$'? This is NMEA - or SBF if the next byte is '@'
                        state = looking_for_at_or_NMEA
                        message_start_byte = processed # Record the message start byte for resync reporting
                    elif (c == 0xD3): # Have we found RTCM 0xD3?
                        state = looking_for_RTCM_len1 # Now keep going until we receive the checksum
                        protocol = 'RTCM'
                        rtcm_expected_csum = 0 # Reset the RTCM csum with a seed of 0. Update it as each character arrives
                        rtcm_expected_csum = self.crc24q(c, rtcm_expected_csum) # Update expected checksum
                        message_start_byte = processed # Record the message start byte for resync reporting
                    elif (c == 0xAA): # Have we found Unicore binary sync byte 1 (0xAA)?
                        state = looking_for_UC_44 # Now look for Sync Char 2 (0x44)
                        protocol = 'Unicore binary'
                        uc_expected_crc = self.crc32unicore(c, 0) # The CRC includes the sync bytes
                        message_start_byte = processed # Record the message start byte for resync reporting
                    elif (c == 0x23): # Have we found a Unicore ASCII '#'?
                        state = looking_for_UC_asterix # Now keep going until we receive an asterix
                        protocol = 'Unicore ASCII'
                        uc_ascii_length = 0
                        uc_ascii_name = ''
                        uc_ascii_name_done = False
                        uc_expected_crc = 0 # The CRC does not include the '#'
                        uc_ascii_xor = 0
                        message_start_byte = processed # Record the message start byte for resync reporting
                    else:
                        if (state == looking_for_sync): # Sync has been lost: this byte is not the start of a message
                            lost_reason = "Was expecting the start of a message but received 0x%02X!"%c
                            protocol = None
                            message_start_byte = processed
                        state = sync_lost

                # '$' received: SBF if this is '@', otherwise NMEA
                elif (state == looking_for_at_or_NMEA):
                    if (c == 0x40): # '@'
                        state = looking_for_SBF_CRC1
                        protocol = 'SBF'
                    else:
                        state = looking_for_asterix # This is NMEA. Process this byte as the first NMEA character (below)
                        protocol = 'NMEA'
                        nmea_length = 0 # Reset nmea_length then use it to check for excessive message length
                        nmea_csum = 0 # Reset the nmea_csum. Update it as each character arrives
                        nmea_char_1 = 0x30 # Reset the first five NMEA chars to something invalid
                        nmea_char_2 = 0x30
                        nmea_char_3 = 0x30
                        nmea_char_4 = 0x30
                        nmea_char_5 = 0x30
                        nmea_string = None
                        nmea_name = ''
                        nmea_name_done = False
                        nmea_field2 = ''
                        nmea_field2_done = False
                        if self.printGNTXT == True:
                            nmea_string = '$'

                # UBX messages
                elif (state == looking_for_62):
                    if (c == 0x62): # Have we found Sync Char 2 (0x62) when we were expecting one?
                        ubx_expected_checksum_A = 0 # Reset the expected checksum
                        ubx_expected_checksum_B = 0
                        state = looking_for_class # Now look for Class byte
                    else:
                        lost_reason = "Was expecting UBX Sync Char 2 (0x62) but did not receive one!"
                elif (state == looking_for_class):
                    ubx_class = c
                    ubx_expected_checksum_A, ubx_expected_checksum_B = self.csum(c, ubx_expected_checksum_A, ubx_expected_checksum_B)
                    state = looking_for_ID # Now look for ID byte
                elif (state == looking_for_ID):
                    ubx_ID = c
                    ubx_expected_checksum_A, ubx_expected_checksum_B = self.csum(c, ubx_expected_checksum_A, ubx_expected_checksum_B)
                    message_type = '0x%02X 0x%02X %s'%(ubx_class, ubx_ID, UBX_MESSAGE_NAMES.get((ubx_class, ubx_ID), '(unknown)')) # Record the message type
                    state = looking_for_length_LSB # Now look for length LSB
                elif (state == looking_for_length_LSB):
                    ubx_length = c # Store the length LSB
                    ubx_expected_checksum_A, ubx_expected_checksum_B = self.csum(c, ubx_expected_checksum_A, ubx_expected_checksum_B)
                    state = looking_for_length_MSB # Now look for length MSB
                elif (state == looking_for_length_MSB):
                    ubx_length = ubx_length + (c * 256) # Add the length MSB
                    ubx_expected_checksum_A, ubx_expected_checksum_B = self.csum(c, ubx_expected_checksum_A, ubx_expected_checksum_B)
                    message_length = ubx_length + 8 # Include the header, class, ID, length and checksum bytes
                    if ubx_length > 0:
                        state = processing_UBX_payload # Now look for payload bytes (length: ubx_length)
                    else:
                        state = looking_for_checksum_A # Zero length message. Go straight to checksum A
                elif (state == processing_UBX_payload):
                    ubx_length = ubx_length - 1 # Decrement length by one
                    ubx_expected_checksum_A, ubx_expected_checksum_B = self.csum(c, ubx_expected_checksum_A, ubx_expected_checksum_B)
                    if (ubx_length == 0):
                        state = looking_for_checksum_A # If we have received length payload bytes, look for checksum bytes
                elif (state == looking_for_checksum_A):
                    ubx_checksum_A = c
                    state = looking_for_checksum_B
                elif (state == looking_for_checksum_B):
                    ubx_checksum_B = c
                    if ((ubx_expected_checksum_A != ubx_checksum_A) or (ubx_expected_checksum_B != ubx_checksum_B)):
                        lost_reason = "UBX checksum error!"
                    else:
                        message_valid = True

                # SBF blocks
                elif (state == looking_for_SBF_CRC1):
                    sbf_crc = c
                    state = looking_for_SBF_CRC2
                elif (state == looking_for_SBF_CRC2):
                    sbf_crc |= c << 8
                    state = looking_for_SBF_ID1
                elif (state == looking_for_SBF_ID1):
                    sbf_ID = c
                    sbf_expected_crc = self.crc16ccitt(c, 0) # The CRC starts with the ID
                    state = looking_for_SBF_ID2
                elif (state == looking_for_SBF_ID2):
                    sbf_ID |= c << 8
                    sbf_expected_crc = self.crc16ccitt(c, sbf_expected_crc)
                    block_number = sbf_ID & 0x1FFF # Bits 0-12 are the block number
                    message_type = '%4i %s'%(block_number, SBF_BLOCK_NAMES.get(block_number, '(unknown)')) # Record the message type
                    state = looking_for_SBF_length1
                elif (state == looking_for_SBF_length1):
                    sbf_length = c
                    sbf_expected_crc = self.crc16ccitt(c, sbf_expected_crc)
                    state = looking_for_SBF_length2
                elif (state == looking_for_SBF_length2):
                    sbf_length |= c << 8
                    sbf_expected_crc = self.crc16ccitt(c, sbf_expected_crc)
                    if (sbf_length < 8) or ((sbf_length % 4) != 0): # The length includes the header and is always a multiple of 4
                        lost_reason = "Invalid SBF block length (%i)!"%sbf_length
                    else:
                        message_length = sbf_length
                        sbf_remaining = sbf_length - 8
                        if (sbf_remaining > 0):
                            state = processing_SBF_body
                        elif (sbf_expected_crc != sbf_crc):
                            lost_reason = "SBF CRC error!"
                        else:
                            message_valid = True
                elif (state == processing_SBF_body):
                    sbf_expected_crc = self.crc16ccitt(c, sbf_expected_crc)
                    sbf_remaining -= 1
                    if (sbf_remaining == 0):
                        if (sbf_expected_crc != sbf_crc):
                            lost_reason = "SBF CRC error!"
                        else:
                            message_valid = True

                # Unicore binary messages
                elif (state == looking_for_UC_44):
                    if (c == 0x44):
                        uc_expected_crc = self.crc32unicore(c, uc_expected_crc)
                        state = looking_for_UC_B5
                    else:
                        lost_reason = "Was expecting Unicore binary Sync Char 2 (0x44) but did not receive one!"
                elif (state == looking_for_UC_B5):
                    if (c == 0xB5):
                        uc_expected_crc = self.crc32unicore(c, uc_expected_crc)
                        uc_header_bytes = 3
                        state = processing_UC_header
                    else:
                        lost_reason = "Was expecting Unicore binary Sync Char 3 (0xB5) but did not receive one!"
                elif (state == processing_UC_header):
                    uc_expected_crc = self.crc32unicore(c, uc_expected_crc)
                    if (uc_header_bytes == 4): # Message ID LSB
                        uc_ID = c
                    elif (uc_header_bytes == 5): # Message ID MSB
                        uc_ID |= c << 8
                        if uc_ID in UNICORE_MESSAGE_NAMES:
                            message_type = '%i %sB'%(uc_ID, UNICORE_MESSAGE_NAMES[uc_ID]) # Record the message type
                        else:
                            message_type = '%i (unknown)'%uc_ID
                    elif (uc_header_bytes == 6): # Message Length LSB
                        uc_length = c
                    elif (uc_header_bytes == 7): # Message Length MSB
                        uc_length |= c << 8
                        message_length = 24 + uc_length + 4 # Include the header and the CRC
                    uc_header_bytes += 1
                    if (uc_header_bytes == 24): # Header complete
                        uc_remaining = uc_length
                        uc_crc = 0
                        uc_crc_bytes = 0
                        if (uc_remaining > 0):
                            state = processing_UC_data
                        else:
                            state = looking_for_UC_CRC
                elif (state == processing_UC_data):
                    uc_expected_crc = self.crc32unicore(c, uc_expected_crc)
                    uc_remaining -= 1
                    if (uc_remaining == 0):
                        state = looking_for_UC_CRC
                elif (state == looking_for_UC_CRC):
                    uc_crc |= c << (8 * uc_crc_bytes) # Little endian
                    uc_crc_bytes += 1
                    if (uc_crc_bytes == 4):
                        if (uc_crc != uc_expected_crc):
                            lost_reason = "Unicore binary CRC error!"
                        else:
                            message_valid = True

                # Unicore ASCII messages
                elif (state == looking_for_UC_asterix):
                    uc_ascii_length += 1 # Increase the message length count
                    if (uc_ascii_length > max_uc_ascii_len): # If the length is greater than max_uc_ascii_len, something bad must have happened (sync_lost)
                        lost_reason = "Excessive Unicore ASCII message length!"
                    elif not is_printable(c):
                        lost_reason = "Non-printable character (0x%02X) in Unicore ASCII message!"%c
                    elif (c == 0x2A) and not uc_ascii_name_done: # The message must have a name, followed by a ',' or ';'
                        lost_reason = "Unicore ASCII message has no name!"
                    elif (c == 0x2A): # Asterix received. Don't include it in the CRC
                        uc_ascii_crc_chars = []
                        message_type = uc_ascii_name
                        state = looking_for_UC_CRC_chars
                    else:
                        if not uc_ascii_name_done: # The message name ends at the first ',' (or ';')
                            if ((c == 0x2C) or (c == 0x3B)) and (len(uc_ascii_name) > 0):
                                uc_ascii_name_done = True
                            elif not is_valid_name_char(c, len(uc_ascii_name) == 0):
                                lost_reason = "Invalid Unicore ASCII message name character (0x%02X)!"%c
                            elif (len(uc_ascii_name) < 32):
                                uc_ascii_name += chr(c)
                        uc_expected_crc = self.crc32unicore(c, uc_expected_crc)
                        uc_ascii_xor ^= c
                elif (state == looking_for_UC_CRC_chars):
                    # Collect the CRC / checksum characters until the CR: 8 characters for a CRC, 2 for a checksum
                    if (c >= 0x61) and (c <= 0x66): # Convert a-f to upper case
                        c -= 0x20
                    if (c == 0x0D): # CR
                        checksum_includes_start = False
                        if (len(uc_ascii_crc_chars) == 8):
                            if (uc_ascii_crc_chars != self.hexChars(uc_expected_crc, 8)):
                                lost_reason = "Unicore ASCII CRC error!"
                        elif (len(uc_ascii_crc_chars) == 2):
                            if (uc_ascii_crc_chars == self.hexChars(uc_ascii_xor, 2)):
                                pass
                            elif (uc_ascii_crc_chars == self.hexChars(uc_ascii_xor ^ 0x23, 2)): # The checksum includes the '#'
                                checksum_includes_start = True
                            else:
                                lost_reason = "Unicore ASCII checksum error!"
                        else:
                            lost_reason = "Unicore ASCII CRC / checksum is not 8 or 2 characters!"
                        if lost_reason is None:
                            state = looking_for_UC_term2
                    elif ((c >= 0x30) and (c <= 0x39)) or ((c >= 0x41) and (c <= 0x46)): # 0-9 or A-F
                        uc_ascii_crc_chars.append(c)
                        if (len(uc_ascii_crc_chars) > 8):
                            lost_reason = "Unicore ASCII CR not found!"
                    else:
                        lost_reason = "Invalid Unicore ASCII CRC / checksum character (0x%02X)!"%c
                elif (state == looking_for_UC_term2):
                    if (c != 0x0A):
                        lost_reason = "Unicore ASCII LF not found!"
                    else:
                        message_length = uc_ascii_length + 1 + len(uc_ascii_crc_chars) + 2 # Include the '#', the CRC / checksum and the CR LF
                        message_valid = True

                # NMEA messages
                elif (state == looking_for_asterix):
                    pass # Processed below, so the first NMEA character - after the '$' - can be processed in the same pass

                elif (state == looking_for_csum1):
                    # Store the first NMEA checksum character
                    if (c >= 0x61) and (c <= 0x66): # Convert a-f to upper case
                        c -= 0x20
                    nmea_csum1 = c
                    if nmea_string is not None:
                        nmea_string += chr(c)
                    state = looking_for_csum2
                elif (state == looking_for_csum2):
                    # Store the second NMEA checksum character
                    if (c >= 0x61) and (c <= 0x66): # Convert a-f to upper case
                        c -= 0x20
                    nmea_csum2 = c
                    # Now check if the checksum is correct
                    checksum_includes_start = False
                    if (nmea_csum1 == nmea_expected_csum1) and (nmea_csum2 == nmea_expected_csum2):
                        pass
                    elif (nmea_csum1 == nmea_alternate_csum1) and (nmea_csum2 == nmea_alternate_csum2):
                        checksum_includes_start = True # The checksum includes the '$' (older UM980 firmware)
                    else:
                        # The checksum does not match so sync_lost
                        lost_reason = "NMEA checksum error!"
                    if lost_reason is None:
                        # Checksum was valid so wait for the terminators
                        if nmea_string is not None:
                            nmea_string += chr(c)
                        state = looking_for_term1
                elif (state == looking_for_term1):
                    # Check if this is CR
                    if (c != 0x0D):
                        lost_reason = "NMEA CR not found!"
                    else:
                        if nmea_string is not None:
                            nmea_string += chr(c)
                        state = looking_for_term2
                elif (state == looking_for_term2):
                    # Check if this is LF
                    if (c != 0x0A):
                        lost_reason = "NMEA LF not found!"
                    else:
                        message_length = nmea_length
                        message_valid = True
                        # Print GNTXT
                        if nmea_string is not None and self.printGNTXT == True:
                            nmea_string += chr(c)
                            print(nmea_string)
                        nmea_string = None

                # RTCM messages
                elif (state == looking_for_RTCM_len1):
                    rtcm_length = (c & 0x03) << 8 # Extract length
                    rtcm_expected_csum = self.crc24q(c, rtcm_expected_csum) # Update expected checksum
                    state = looking_for_RTCM_len2
                elif (state == looking_for_RTCM_len2):
                    rtcm_length |= c # Extract length
                    message_length = rtcm_length + 6 # Include the header, length and checksum bytes
                    rtcm_expected_csum = self.crc24q(c, rtcm_expected_csum) # Update expected checksum
                    message_type = '' # No message type yet
                    if (rtcm_length > 0):
                        state = looking_for_RTCM_type1
                    else:
                        state = looking_for_RTCM_csum1
                elif (state == looking_for_RTCM_type1):
                    rtcm_type = c << 4 # Extract type
                    rtcm_expected_csum = self.crc24q(c, rtcm_expected_csum) # Update expected checksum
                    rtcm_length = rtcm_length - 1 # Decrement length by one
                    if (rtcm_length > 0):
                        state = looking_for_RTCM_type2
                    else:
                        state = looking_for_RTCM_csum1
                elif (state == looking_for_RTCM_type2):
                    rtcm_type |= c >> 4 # Extract type
                    message_type = '%04i'%rtcm_type # Record the message type
                    rtcm_subtype = (c & 0x0F) << 8 # Extract sub-type
                    rtcm_expected_csum = self.crc24q(c, rtcm_expected_csum) # Update expected checksum
                    rtcm_length = rtcm_length - 1 # Decrement length by one
                    if (rtcm_length > 0):
                        state = looking_for_RTCM_subtype
                    else:
                        state = looking_for_RTCM_csum1
                elif (state == looking_for_RTCM_subtype):
                    rtcm_subtype |= c # Extract sub-type
                    if (rtcm_type == 4072): # Record the sub-type but only for 4072 (u-blox) and 4076 (IGS SSR) messages
                        message_type = message_type + '_%i'%rtcm_subtype
                    elif (rtcm_type == 4076): # The IGS SSR sub-type is bits 15-22: IDF002, after the 12-bit message number and 3-bit version
                        message_type = message_type + '_%03i'%((rtcm_subtype >> 1) & 0xFF)
                    rtcm_expected_csum = self.crc24q(c, rtcm_expected_csum) # Update expected checksum
                    rtcm_length = rtcm_length - 1 # Decrement length by one
                    if (rtcm_length > 0):
                        state = processing_RTCM_payload
                    else:
                        state = looking_for_RTCM_csum1
                elif (state == processing_RTCM_payload):
                    rtcm_expected_csum = self.crc24q(c, rtcm_expected_csum) # Update expected checksum
                    rtcm_length = rtcm_length - 1 # Decrement length by one
                    if (rtcm_length == 0):
                        state = looking_for_RTCM_csum1
                elif (state == looking_for_RTCM_csum1):
                    rtcm_actual_csum = c << 8
                    state = looking_for_RTCM_csum2
                elif (state == looking_for_RTCM_csum2):
                    rtcm_actual_csum |= c
                    rtcm_actual_csum <<= 8
                    state = looking_for_RTCM_csum3
                elif (state == looking_for_RTCM_csum3):
                    rtcm_actual_csum |= c
                    if (rtcm_expected_csum != rtcm_actual_csum):
                        lost_reason = "RTCM checksum error!"
                    else:
                        message_valid = True

                # NMEA message characters (including the first character after the '$')
                if (state == looking_for_asterix):
                    nmea_length = nmea_length + 1 # Increase the message length count
                    if nmea_string is not None:
                        nmea_string += chr(c)
                    if (nmea_length > max_nmea_len): # If the length is greater than max_nmea_len, something bad must have happened (sync_lost)
                        lost_reason = "Excessive NMEA message length!"
                        nmea_string = None
                    elif not is_printable(c):
                        lost_reason = "Non-printable character (0x%02X) in NMEA message!"%c
                        nmea_string = None
                    else:
                        # If this is one of the first five characters, store it
                        if (nmea_length <= 5):
                            if (nmea_length == 1):
                                nmea_char_1 = c
                            elif (nmea_length == 2):
                                nmea_char_2 = c
                            elif (nmea_length == 3):
                                nmea_char_3 = c
                            elif (nmea_length == 4):
                                nmea_char_4 = c
                            else: # nmea_length == 5
                                nmea_char_5 = c
                                if (nmea_char_5 == 0x2C): # Check for a 4-character message type (e.g. PUBX, KSXT)
                                    message_type = chr(nmea_char_1) + chr(nmea_char_2) + chr(nmea_char_3) + chr(nmea_char_4)
                                else:
                                    message_type = chr(nmea_char_1) + chr(nmea_char_2) + chr(nmea_char_3) + chr(nmea_char_4) + chr(nmea_char_5) # Record the message type
                                if (message_type != "GNTXT"): # Reset nmea_string if this is not GNTXT
                                    nmea_string = None
                        # Record the second field (up to 8 characters), after the ',' which ends the name
                        if nmea_name_done and not nmea_field2_done:
                            if (c == 0x2C) or (c == 0x2A):
                                nmea_field2_done = True
                            elif (len(nmea_field2) < 8):
                                nmea_field2 += chr(c)
                        # Record the message name: the characters before the first ','
                        if not nmea_name_done:
                            if ((c == 0x2C) or (c == 0x2A)) and (len(nmea_name) > 0):
                                nmea_name_done = True
                            elif not is_valid_name_char(c, len(nmea_name) == 0):
                                lost_reason = "Invalid NMEA message name character (0x%02X)!"%c
                                nmea_string = None
                            elif (len(nmea_name) < 16):
                                nmea_name += chr(c)
                        # Now check if this is an '*'
                        if (c == 0x2A):
                            # Asterix received
                            # Don't exOR it into the checksum
                            # Instead calculate what the expected checksum should be (nmea_csum in ASCII hex)
                            nmea_expected_csum1, nmea_expected_csum2 = self.hexChars(nmea_csum, 2)
                            nmea_alternate_csum1, nmea_alternate_csum2 = self.hexChars(nmea_csum ^ 0x24, 2) # Including the '$' (older UM980 firmware)
                            message_type = self.nmeaMessageType(nmea_name, nmea_field2) # e.g. GNGGA Global Positioning System Fix Data
                            # Next, look for the first csum character
                            state = looking_for_csum1
                        else:
                            # Now update the checksum
                            # The checksum is the exclusive-OR of all characters between the $ and the *
                            nmea_csum = nmea_csum ^ c

                # Check if the file ends part way through a message. E.g. the length of a false start (found while
                # re-syncing) can be much larger than the rest of the file. Treat this as a failure and rewind
                if (processed >= filesize - 1) and (not message_valid) and (lost_reason is None) and (state != looking_for_sync) and (state != sync_lost):
                    lost_reason = "The file ends part way through the message!"

                # A valid message has been received
                if message_valid:
                    state = looking_for_sync # Go back to looking for a new sync character
                    valid_messages += 1
                    if ((protocol == 'NMEA') or (protocol == 'Unicore ASCII')) and checksum_includes_start:
                        start_char_in_checksum[protocol] = start_char_in_checksum.get(protocol, 0) + 1
                    if protocol not in messages:
                        messages[protocol] = {}
                    if (protocol == 'RTCM') and (message_length < 8): # RTCM message must contain at least 2 (+6) bytes to include a valid mesage type
                        pass
                    else:
                        if (protocol == 'RTCM'):
                            message_type = self.rtcmMessageType(message_type) # Add the message name
                        # Check if we have seen this message type before
                        if message_type in messages[protocol]:
                            messages[protocol][message_type] += 1 # if we have, increment its count
                        else:
                            messages[protocol][message_type] = 1 # if we have not, set its count to 1
                        if message_length > longest.get(protocol, 0): # Update the longest message length
                            longest[protocol] = message_length
                    if (resync_in_progress == True): # Check if we are resyncing
                        resync_in_progress = False # Clear the flag now that a valid message has been received
                        if (valid_messages == 1): # This is the first valid message
                            if (message_start_byte > 0):
                                print("The first valid message starts at byte "+str(message_start_byte)+". The "+str(message_start_byte)+" bytes before it were discarded")
                                print()
                        else:
                            resyncs += 1 # Increment the number of successful resyncs
                            print("Sync successfully re-established at byte "+str(processed)+". The "+protocol+" message started at byte "+str(message_start_byte)
                                  +". "+str(message_start_byte - sync_lost_at)+" bytes were discarded")
                            print()
                        if (fo):
                            fo.seek(rewind_repair_file_to) # Rewind the repaired file
                            repaired_file_bytes = rewind_repair_file_to
                            fi.seek(message_start_byte) # Copy the valid message into the repair file
                            repaired_bytes_to_write = 1 + processed - message_start_byte
                            fileBytes = fi.read(repaired_bytes_to_write)
                            fo.write(fileBytes)
                            repaired_file_bytes = repaired_file_bytes + repaired_bytes_to_write
                            rewind_repair_file_to = repaired_file_bytes
                    else:
                        if (fo):
                            rewind_repair_file_to = repaired_file_bytes # Rewind repair file to here if sync is lost

                # Sync has been lost
                elif lost_reason is not None:
                    state = sync_lost
                    if (resync_in_progress == False): # Report only the first failure of each sync loss
                        print("Panic!! "+lost_reason)
                        if protocol is None:
                            print("Sync lost at byte "+str(processed)+". Attempting to re-sync.")
                        else:
                            print("Sync lost at byte "+str(processed)+". The "+protocol+" message started at byte "+str(message_start_byte)+". Attempting to re-sync.")
                        print()
                        sync_lost_at = message_start_byte
                        resync_in_progress = True
                        rewind_attempts += 1 # Increment the number of rewind attempts
                        if (rewind_attempts > self.max_rewinds): # Only rewind up to max_rewind times
                            print("Panic! Maximum rewind attempts reached! Aborting...")
                            keepGoing = False
                    if keepGoing and (message_start_byte + 1 < filesize):
                        # Rewind to the byte after the start of the failed message, and search from there
                        fi.seek(message_start_byte + 1) # Rewind the file
                        processed = message_start_byte # Rewind processed too! (processed is incremented at the start of the loop)
                        continue

                # Check if the end of the file has been reached
                if (processed >= filesize - 1):
                    keepGoing = False

        finally:
            fi.close() # Close the file

            if (fo):
                fo.seek(rewind_repair_file_to) # Discard any partial message at the very end of the repair file
                fo.truncate()
                fo.close()

            # Print the file statistics
            print()
            processed += 1
            print('Processed',processed,'bytes')
            print('File size was',filesize)
            if (processed != filesize):
                print('FILE SIZE MISMATCH!!')
            if (state != looking_for_sync):
                print('The file does not end with a complete, valid message')
            print('Total valid messages:',valid_messages)
            units = {'NMEA': 'characters', 'Unicore ASCII': 'characters'}
            for p in PROTOCOLS:
                if p in messages:
                    print()
                    print('%s: longest valid message was %i %s'%(p, longest.get(p, 0), units.get(p, 'bytes')))
                    width = max(len(key) for key in messages[p].keys()) if len(messages[p]) > 0 else 0
                    for key in sorted(messages[p].keys(), key=lambda k: [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', k)]): # Natural sort
                        spaces = ' ' * (width - len(key))
                        print('  Message type:',key,spaces,'Total:',messages[p][key])
                    if p in start_char_in_checksum:
                        print('  %i message(s) had a checksum which includes the %s (a Unicore UM980 quirk)'%(start_char_in_checksum[p], '$' if p == 'NMEA' else '#'))
            print()
            if (resyncs > 0):
                print('Number of successful resyncs:',resyncs)
                print()
            if (fo):
                print('Repaired data written to:', self.repairFilename)
                print()

# For backward compatibility with the u-blox GNSS library's UBX_Integrity_Checker.py
UBX_Integrity_Checker = GNSS_Log_Integrity_Checker

if __name__ == '__main__':

    import argparse

    parser = argparse.ArgumentParser(description='SparkFun GNSS Log Integrity Checker: checks UBX, SBF, Unicore binary, Unicore ASCII, NMEA and RTCM data')
    parser.add_argument('logFile', metavar='logFile', type=str, help='The path to the log file')
    parser.add_argument('-r', '--repairFile', required=False, type=str, default=None, help='The path to the repair file')
    parser.add_argument('--GNTXT', default=False, action='store_true', help='Display any GNTXT messages found')
    parser.add_argument('-rw', '--rewinds', required=False, type=int, default=100, help='The maximum number of file rewinds')
    args = parser.parse_args()

    checker = GNSS_Log_Integrity_Checker(args.logFile, args.repairFile, args.GNTXT, args.rewinds)

    checker.checkIntegrity()
