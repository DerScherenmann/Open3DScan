# Raw recording metadata and completion

The existing `RAPTRAW1` container and 28-byte record header remain unchanged. The reader rejects
partial headers, partial payloads and payload lengths above 32 MiB. All fields are little-endian.

| Kind | Payload | Header interpretation |
| --- | --- | --- |
| 1 / 2 | Original IR1 / IR2 transport bytes | Dimensions, FOURCC, V4L2 sequence, host CLOCK_MONOTONIC timestamp |
| 3 | Original RGB YUYV bytes | Same camera metadata |
| 4 | Original HID report, including buttons | FOURCC `HID1`; host receipt timestamp; device sample timestamps remain inside payload |
| 5 | Original calibration blob | Sequence `0x200000` (legacy `0`) = laser flash; `4026` = active depth parameters; `4027` = active runtime table |
| 6 | Three bytes: schema version `1`, mode, require-markers | Mode `0` laser, `1` full NIR, `2` binned NIR; require-markers `0`/`1` |
| 7 | Empty | Clean recording completion, emitted only after all preceding records were written without queue/disk errors |

Metadata precedes image data. NIR recordings must include active 4026 and 4027 blobs obtained
after the mode switch, not laser calibration alone. New replay requires kind 6 and a clean kind 7;
records after kind 7 are an error. Historical readers that only understand kinds 1–5 will reject
new metadata records. Original historical recordings are not modified or silently upgraded.

A host HID receipt timestamp permits inspection of clock relationships. It is not a calibrated
conversion of the firmware IMU clock into exposure time. Original reports preserve evidence for
later clock calibration and deterministic parser tests.
