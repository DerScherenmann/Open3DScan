#!/usr/bin/env python3
"""Decode Linux usbmon pcap/pcapng captures of the CR-Scan Raptor (UVC XU + HID IMU).

Supports both classic PCAP and PCAPNG with DLT_USB_LINUX (189) or DLT_USB_LINUX_MMAPPED (220).
Focuses on USB Control transfers (UVC Extension Unit SET_CUR/GET_CUR on Units 4, 8, 12)
and HID Interrupt IN packets (EP 0x85), filtering out high-volume video bulk frames.
"""

import struct
import sys
from pathlib import Path

UVC_REQ_NAMES = {
    0x01: "SET_CUR",
    0x81: "GET_CUR",
    0x82: "GET_MIN",
    0x83: "GET_MAX",
    0x84: "GET_RES",
    0x85: "GET_LEN",
    0x86: "GET_INFO",
    0x87: "GET_DEF",
}


def iter_packets(data: bytes):
    """Yield (linktype, timestamp_s, packet_bytes) from a pcap or pcapng file."""
    magic = struct.unpack_from("<I", data, 0)[0]
    if magic in (0xA1B2C3D4, 0xA1B23C4D):
        # Classic PCAP little-endian
        _, _, _, _, _, _, linktype = struct.unpack_from("<IHHiIII", data, 0)
        off = 24
        while off + 16 <= len(data):
            ts_sec, ts_sub, incl_len, _ = struct.unpack_from("<IIII", data, off)
            off += 16
            pkt = data[off : off + incl_len]
            off += incl_len
            ts = ts_sec + ts_sub / (1e9 if magic == 0xA1B23C4D else 1e6)
            yield linktype, ts, pkt
    elif magic == 0x0A0D0D0A:
        # PCAPNG
        off = 0
        if_linktypes = []
        while off + 8 <= len(data):
            btype, blen = struct.unpack_from("<II", data, off)
            if blen < 12 or off + blen > len(data):
                break
            body = data[off + 8 : off + blen - 4]
            if btype == 0x00000001:  # IDB
                lt = struct.unpack_from("<H", body, 0)[0]
                if_linktypes.append(lt)
            elif btype == 0x00000006:  # EPB
                iface_id, ts_hi, ts_lo, cap_len, _ = struct.unpack_from("<IIIII", body, 0)
                pkt = body[20 : 20 + cap_len]
                lt = if_linktypes[iface_id] if iface_id < len(if_linktypes) else 220
                ts = ((ts_hi << 32) | ts_lo) / 1e6
                yield lt, ts, pkt
            off += blen
    else:
        raise ValueError(f"Unsupported capture magic: 0x{magic:08x}")


def fmt_preview(b: bytes, max_bytes: int = 48) -> str:
    h = " ".join(f"{x:02x}" for x in b[:max_bytes])
    if len(b) > max_bytes:
        h += f" ... (+{len(b) - max_bytes}B)"
    return h


def main():
    if len(sys.argv) < 2:
        print(f"Usage: {sys.argv[0]} <capture.pcapng>", file=sys.stderr)
        sys.exit(1)

    path = Path(sys.argv[1])
    raw = path.read_bytes()

    pending_ctrl = {}  # urb_id -> (bmRequestType, bRequest, wValue, wIndex, wLength)
    ctrl_count = 0
    hid_count = 0
    hid_samples = []
    t0 = None

    for lt, ts, pkt in iter_packets(raw):
        if t0 is None:
            t0 = ts
        hdr_len = 64 if lt == 220 else 48
        if len(pkt) < hdr_len:
            continue

        urb_id, ev_type, xfer_type, ep, dev_num, bus_num, setup_flag, data_flag = (
            struct.unpack_from("<QBBBBHbb", pkt, 0)
        )
        # xfer_type: 0=ISO, 1=INT, 2=CTRL, 3=BULK
        payload = pkt[hdr_len:]

        if xfer_type == 1 and (ep & 0x7F) == 5 and ev_type == ord("C") and payload:
            hid_count += 1
            if len(hid_samples) < 5:
                hid_samples.append((ts - t0, payload))
            continue

        if xfer_type != 2:
            continue

        if ev_type == ord("S") and setup_flag == 0:
            bm_req, b_req, w_val, w_idx, w_len = struct.unpack_from("<BBHHH", pkt, 40)
            pending_ctrl[urb_id] = (bm_req, b_req, w_val, w_idx, w_len)
            if bm_req == 0x21:  # Class Interface OUT (UVC SET_*)
                unit = (w_idx >> 8) & 0xFF
                iface = w_idx & 0xFF
                sel = (w_val >> 8) & 0xFF
                rname = UVC_REQ_NAMES.get(b_req, f"0x{b_req:02x}")
                ctrl_count += 1
                print(
                    f"[{ts - t0:8.3f}s] OUT {rname:8s} if={iface} unit={unit:2d} sel={sel:2d} "
                    f"len={len(payload):4d} | {fmt_preview(payload)}"
                )
        elif ev_type == ord("C") and urb_id in pending_ctrl:
            bm_req, b_req, w_val, w_idx, w_len = pending_ctrl.pop(urb_id)
            if bm_req == 0xA1 and payload:  # Class Interface IN (UVC GET_*)
                unit = (w_idx >> 8) & 0xFF
                iface = w_idx & 0xFF
                sel = (w_val >> 8) & 0xFF
                rname = UVC_REQ_NAMES.get(b_req, f"0x{b_req:02x}")
                ctrl_count += 1
                print(
                    f"[{ts - t0:8.3f}s]  IN {rname:8s} if={iface} unit={unit:2d} sel={sel:2d} "
                    f"len={len(payload):4d} | {fmt_preview(payload)}"
                )

    print(f"\nSummary: {ctrl_count} UVC class control transfers, {hid_count} HID EP5 packets.")
    if hid_samples:
        print("First HID EP5 packets:")
        for dt, hp in hid_samples:
            print(f"  [{dt:8.3f}s] ({len(hp)} B): {fmt_preview(hp, 32)}")


if __name__ == "__main__":
    main()
