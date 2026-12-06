# CR-Scan Raptor — UVC Extension Unit (XU) Channel Map

Probed live via `raptor-cli xu-probe` (`UVCIOC_CTRL_QUERY` `GET_INFO` + `GET_LEN`, read-only).

## Unit 4 — Primary Orbbec Control XU (`/dev/video0`, Interface 0)
GUID: `{a55751a1-f3c5-4a5e-8d5a-6854b8fa2716}`

| Selector | Length (bytes) | `GET_INFO` | Access | Observed Role (OrbbecSDK Convention) |
| :--- | :---: | :---: | :---: | :--- |
| `1` | `512` | `0x03` | `RW` | Primary vendor property / command-response packet channel |
| `2` | `64` | `0x03` | `RW` | Short control / register command channel |
| `3` | `1024` | `0x03` | `RW` | Bulk data transfer channel (calibration blobs, LUTs, firmware tables) |

## Unit 8 — Secondary IR XU (`/dev/video2`, Interface 2)
GUID: `{4242524f-0000-0000-0000-000000000001}` (`"ORBB"` #1)

| Selector | Length (bytes) | `GET_INFO` | Access |
| :--- | :---: | :---: | :---: |
| `1` | `4` | `0x03` | `RW` |
| `2` | `4` | `0x01` | `R-` |
| `3` | `4` | `0x03` | `RW` |

## Unit 12 — RGB XU (`/dev/video4`, Interface 4)
GUID: `{4242524f-0000-0000-0000-000000000002}` (`"ORBB"` #2)
- Selectors `1..=32` did not respond to `GET_INFO` in idle state.
