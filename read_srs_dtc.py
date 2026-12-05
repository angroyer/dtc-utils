"""Read DTCs from ECU SRS/AIRBAG and probe squibs when B1346 is reported."""

import sys

sys.stdout.reconfigure(encoding="utf-8")

from PyJ2534.PyJ2534 import get_interfaces, load_interface, ProtocolID

from read_ecu_dtc import (
    hexs, read_dtcs_uds, read_dtcs_uds_history, request, setup_flow_filter,
)


# SRS AIRBAG in UDS ECU 0x7D2
TXID = 0x7D2
RXID = 0x7DA

SQUIB_NAMES_01D0 = {
    0: "Driver Airbag Stage 1 (B1346)",
    1: "Driver Airbag Stage 2 (Unused)",
    9: "Passenger Airbag",
    11: "Driver Pretensioner",
    12: "Passenger Pretensioner",
    13: "Driver Side Airbag",
    14: "Passenger Side Airbag",
    17: "Left Curtain Airbag",
    18: "Right Curtain Airbag",
    23: "Aux Squib 1",
    24: "Aux Squib 2",
}

# Decode squib resistance measurements for 1W500 type squibs
# SRS module (95910-1W500, Continental)
def decode_squibs_1w500(payload):
    res = []
    for idx, label in SQUIB_NAMES_01D0.items():
        if idx >= len(payload):
            continue
        b = payload[idx]
        if b == 0xFF:
            status = "OPEN CIRCUIT (MAX)"
        elif b == 0x00:
            status = "UNCONFIGURED / SHORT (0.00 Ω)"
        else:
            ohms = b * 0.05
            state = "OK" if 1.8 <= ohms <= 3.8 else "OUT OF RANGE"
            status = f"{ohms:.2f} Ω ({state})"
        res.append(f"  [{idx:02d}] {label}: 0x{b:02X} -> {status}")
    return "\n".join(res)

# Not used for the moment - Used to discover working DIDs
def discover_dids(iface, channel, txid, rxid):
    request(iface, channel, txid, rxid, b'\x10\x03', 500, expected_prefix=b'\x50\x03')

    # Common Hyundai/Kia SRS DID blocks + standard identification DIDs
    ranges = [
        range(0x0100, 0x0300),
        range(0x1000, 0x1200),
        range(0xF000, 0xF200),
    ]

    for r_block in ranges:
        for did in r_block:
            # Keep extended session alive (TesterPresent 0x3E 0x80) every 16 requests
            if did % 16 == 0:
                request(iface, channel, txid, rxid, b'\x3E\x80', 50)

            payload = bytes([0x22, did >> 8, did & 0xFF])
            prefix = b'\x62' + payload[1:]
            resp = request(iface, channel, txid, rxid, payload, 150, expected_prefix=prefix)

            if resp and resp.startswith(prefix):
                data = resp[3:]
                print(f"FOUND DID 0x{did:04X} ({len(data)} bytes): {hexs(data)}")
            elif resp and len(resp) >= 3 and resp[2] not in (0x31, 0x11):
                # Log non-31 errors (e.g. 0x33 Security Access Required, 0x22 Conditions Not Correct)
                print(f"DID 0x{did:04X}: NRC 0x{resp[2]:02X}")

def read_did_task(iface, channel, txid, rxid, did, decoder):
    """Probe candidate DIDs and return raw data for valid responses."""
    session = request(iface, channel, txid, rxid, b'\x10\x03', 500,
                      expected_prefix=b'\x50\x03')
    if session is None:
        print("  Extended session: no response; probing in the current session.")
    elif session[:2] == b'\x50\x03':
        print(f"  Extended session response: {hexs(session)}")
    elif len(session) >= 3 and session[:2] == b'\x7F\x10':
        print(f"  Extended session: negative response {hexs(session)};"
              " probing in the current session.")
    else:
        print(f"  Extended session: unexpected response {hexs(session)};"
              " probing in the current session.")

    values = {}
    payload = bytes([0x22, did >> 8, did & 0xFF])
    prefix = b'\x62' + payload[1:]
    r = request(iface, channel, txid, rxid, payload, 500,
                expected_prefix=prefix)
    if r is None:
        print(f"  DID 0x{did:04X}: no response")
    elif len(r) >= 3 and r[:2] == b'\x7F\x22':
        print(f"  DID 0x{did:04X}: negative response {hexs(r)}"
                f" (NRC 0x{r[2]:02X})")
    elif len(r) <= 3 or not r.startswith(prefix):
        print(f"  DID 0x{did:04X}: malformed or mismatched response {hexs(r)}")
    else:
        values[did] = r[3:]
        print(f"DID 0x{did:04X}: {hexs(r[3:])} -> \n{decoder(r[3:])}")
    if not values:
        print("  No squib data returned by the candidate DIDs."
              " The correct DID and data layout require manufacturer-specific"
              " definitions for this SRS ECU.")
    return values

def scan_ecu(iface, channel):
    """Scan only the configured ECU using UDS."""
    summary = {}
    fid = setup_flow_filter(iface, channel, TXID, RXID)
    try:
        print(f"\n[UDS] TX=0x{TXID:03X} RX=0x{RXID:03X}")
        resp = request(iface, channel, TXID, RXID, b'\x10\x01', timeout_ms=400)
        if resp is None:
            print("  No response to session probe.")
            return summary
        if not (resp[0] == 0x50 or
                (len(resp) >= 2 and resp[0] == 0x7F and resp[1] == 0x10)):
            print(f"  Unexpected session response: {hexs(resp)}")
            return summary
        print(f"  Session response: {hexs(resp)}")

        primary = read_dtcs_uds(iface, channel, TXID, RXID)
        history = read_dtcs_uds_history(iface, channel, TXID, RXID, primary)
        summary['UDS'] = {code: status for code, status, _ in primary}
        for code, status in history:
            summary['UDS'].setdefault(code, status)
        def print_string(payload):
            return str(payload)
        print(f"\nReading ECU Identification")
        read_did_task(iface, channel, TXID, RXID, 0xF100, print_string)
        for code, status in summary['UDS'].items():
            if code == 'B1346':
                status_text = f'0x{status:02X}' if status is not None else 'unavailable'
                print(f"\nReading squibs for {code}  status={status_text}"
                      "  [AIRBAG SQUIB RESISTANCE]")
                read_did_task(iface, channel, TXID, RXID, 0x01D0, decode_squibs_1w500)
    finally:
        iface.PassThruStopMsgFilter(channel_id=channel, filter_id=fid)

    return summary


def main():
    ifaces = get_interfaces()
    if not ifaces:
        print("No J2534 interface found in registry.")
        return 1

    name, path = next(iter(ifaces.items()))
    print(f"Using J2534 interface: {name}")
    print(f"  DLL: {path}")
    iface = load_interface(path)
    device_id = iface.PassThruOpen()
    try:
        channel = iface.PassThruConnect(
            device_id=device_id, protocol=ProtocolID.ISO15765,
            flags=0, baud=500000,
        )
        try:
            print("Connected (ISO15765 @ 500 kbps)")
            summary = scan_ecu(iface, channel)
            if not summary:
                print("\nECU 0x7D2 did not provide a usable UDS session response.")
                return 1
            for protocol, dtcs in summary.items():
                print(f"\n[{protocol}] DTC summary:")
                if not dtcs:
                    print("  No DTCs reported.")
                for code, status in dtcs.items():
                    flags = ' | '.join(filter(None, [
                        'ACTIVE'    if status & 0x01 else '',
                        'CONFIRMED' if status & 0x08 else '',
                        'HISTORY'   if status & 0x20 else '',
                        'LAMP'      if status & 0x80 else '',
                    ])) if status is not None else None
                    status_text = f'0x{status:02X}' if status is not None else 'unavailable'
                    print(f"  {code}  status={status_text}   [{flags or '-'}]")
            return 0
        finally:
            iface.PassThruDisconnect(channel_id=channel)
    finally:
        iface.PassThruClose(device_id=device_id)


if __name__ == '__main__':
    sys.exit(main())
