#!/usr/bin/env python3
"""Stream-decode a usbmon pcapng: extract Orbbec XU ('GM'/'RB') control transfers.

Prints one line per XU request: time, direction, selector, opcode, prop id,
value/preview. Streaming (chunked) so 4 GB captures fit in memory.
"""
import struct
import sys

OP_NAMES = {
    0x0001: "GET_INT",
    0x0002: "SET_INT",
    0x0003: "GET_STRUCT",
    0x0004: "SET_STRUCT",
    0x0019: "READ_FLASH",
    0x001B: "GET_STRUCT_EXT",
    0x001C: "SET_STRUCT_EXT",
    0x001D: "INIT_RAW",
    0x001E: "RAW_CHUNK",
    0x001F: "FINISH_RAW",
}


def iter_epbs(f):
    """Yield (ts, pkt) from classic pcap or pcapng EPBs, streaming."""
    head = f.read(24)
    if len(head) < 24:
        return
    magic = struct.unpack_from("<I", head, 0)[0]
    if magic in (0xA1B2C3D4, 0xA1B23C4D):
        # Classic PCAP: version(4) tz(4) sigfigs(4) snaplen(4) linktype(2) res(2)
        nano = magic == 0xA1B23C4D
        while True:
            rh = f.read(16)
            if len(rh) < 16:
                return
            ts_sec, ts_sub, incl_len, orig_len = struct.unpack("<IIII", rh)
            if incl_len > 0x400000:
                raise ValueError(f"bad incl_len {incl_len}")
            pkt = f.read(incl_len)
            if len(pkt) < incl_len:
                return
            yield ts_sec + (ts_sub / 1e9 if nano else ts_sub / 1e6), pkt
        return
    if magic != 0x0A0D0D0A:
        raise ValueError(f"unsupported magic {magic:#010x}")
    f.seek(0)
    while True:
        head = f.read(8)
        if len(head) < 8:
            return
        btype, blen = struct.unpack("<II", head)
        if blen < 12 or blen > 0x1000000:
            raise ValueError(f"bad block len {blen} at type {btype:#x}")
        body = f.read(blen - 12)
        if len(body) != blen - 12:
            return
        if btype == 6:  # EPB
            iface_id, ts_hi, ts_lo, cap_len, orig_len = struct.unpack("<IIIII", body[:20])
            yield ((ts_hi << 32) | ts_lo) / 1e6, body[20 : 20 + cap_len]


def main():
    path = sys.argv[1]
    unit_filter = int(sys.argv[2]) if len(sys.argv) > 2 else 4
    with open(path, "rb") as f:
        t0 = None
        pending = {}  # urb_id -> (bmReq, selector, unit, iface)
        n_xu = 0
        for ts, pkt in iter_epbs(f):
            if t0 is None:
                t0 = ts
            if len(pkt) < 64:
                continue
            (urb_id, ev_type, xfer_type, ep, dev_num, bus_num,
             setup_flag, data_flag) = struct.unpack_from("<QBBBBHbb", pkt, 0)
            if xfer_type != 2:
                continue
            if ev_type == ord("S") and setup_flag == 0:
                bm_req, b_req, w_val, w_idx, w_len = struct.unpack_from("<BBHHH", pkt, 40)
                unit = (w_idx >> 8) & 0xFF
                iface = w_idx & 0xFF
                sel = (w_val >> 8) & 0xFF
                pending[urb_id] = (bm_req, sel, unit, iface, b_req)
                if bm_req == 0x21 and unit == unit_filter and b_req == 0x01:
                    payload = pkt[64:]
                    if len(payload) >= 8 and payload[0:2] == b"GM":
                        size_words, opcode, req_id = struct.unpack_from("<HHH", payload, 2)
                        body = payload[8 : 8 + size_words * 2]
                        n_xu += 1
                        op = OP_NAMES.get(opcode, f"?{opcode:#04x}")
                        extra = ""
                        if opcode in (0x0001, 0x0002) and len(body) >= 8:
                            prop, val = struct.unpack_from("<II", body, 0)
                            extra = f"prop={prop} val={val if val < 0x80000000 else val - 0x100000000}"
                        elif body:
                            extra = body[:24].hex(" ") + ("..." if len(body) > 24 else "")
                        print(f"[{ts - t0:9.3f}s] OUT sel={sel} {op:14s} id={req_id:4d} {extra}")
            elif ev_type == ord("C") and urb_id in pending:
                bm_req, sel, unit, iface, b_req = pending.pop(urb_id)
                if bm_req == 0xA1 and unit == unit_filter:
                    payload = pkt[64:]
                    if len(payload) >= 8 and payload[0:2] == b"RB":
                        size_words, opcode, req_id, status = struct.unpack_from("<HHHH", payload, 2)
                        body = payload[10 : 10 + size_words * 2]
                        op = OP_NAMES.get(opcode, f"?{opcode:#04x}")
                        extra = ""
                        if opcode in (0x0001, 0x0003) and len(body) >= 8:
                            prop, val = struct.unpack_from("<II", body, 0)
                            extra = f"prop={prop} val={val}"
                        elif body:
                            extra = body[:24].hex(" ") + ("..." if len(body) > 24 else "")
                        print(f"[{ts - t0:9.3f}s]  IN sel={sel} {op:14s} id={req_id:4d} st={status:#06x} {extra}")
        print(f"\n{n_xu} XU OUT requests on unit {unit_filter}", file=sys.stderr)


if __name__ == "__main__":
    main()
