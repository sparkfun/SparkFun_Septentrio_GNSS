# Utils

Code generators for the SBF block definitions and the RTCM message layouts.

## SBF blocks: `src/sbfBlocks/sbfXxx.h`

The SBF block headers are generated from the mosaic-G5 and mosaic-X5 Firmware Reference Guides. Blocks defined in both guides
are generated from the mosaic-G5 guide (the shared blocks have identical layouts):

```
pdftotext -layout "mosaic-G5 Firmware v1.1.1 Reference Guide.pdf" g5.txt
pdftotext -layout "mosaic-X5 Firmware v4.16.0 Reference Guide.pdf" x5.txt
python3 sbf_extract.py g5.txt g5.json g5B.json > g5_report.txt
python3 sbf_extract.py x5.txt x5.json x5B.json > x5_report.txt
python3 sbf_generate.py ../src/sbfBlocks \
    "mosaic-G5:mosaic-G5 Firmware v1.1.1 Reference Guide" g5.json g5B.json g5.txt \
    "mosaic-X5:mosaic-X5 Firmware v4.16.0 Reference Guide" x5.json x5B.json x5.txt
```

`sbf_extract.py` reads every block table (header fields, sub-blocks and nested sub-blocks) and computes the field offsets.
The reports list every block, field and offset, for checking. `sbf_generate.py` writes one header per block, and
`src/sbfBlockIncludes.inc` (grouped, so that groups can be excluded - see `src/septentrio_config.h`).

## RTCM messages: `src/rtcmDataFields.cpp` and `src/rtcmMessages/rtcmNNNN.h`

The RTCM data field table and message layouts are generated from [pyrtcm](https://github.com/semuconsulting/pyrtcm)
(BSD 3-Clause License):

```
git clone https://github.com/semuconsulting/pyrtcm.git
python3 rtcm_generate.py pyrtcm/src/pyrtcm ../src
```
