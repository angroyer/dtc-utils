"""Display live SRS DID 0x01D0 data until Ctrl+C."""

import sys

sys.stdout.reconfigure(encoding="utf-8")

import time
from datetime import datetime

from PyJ2534.PyJ2534 import get_interfaces, load_interface, ProtocolID

from read_ecu_dtc import hexs, request, setup_flow_filter
from read_srs_dtc import TXID, RXID, decode_squibs_1w500


def stream_live_data(iface, channel):
    session = request(iface, channel, TXID, RXID, b'\x10\x03',
                      timeout_ms=1000, expected_prefix=b'\x50\x03')
    if session is None:
        print("Extended session: no response.")
        return 1
    if session[:2] != b'\x50\x03':
        print(f"Extended session failed: {hexs(session)}")
        return 1
    header = (
        f"SRS live data: TX=0x{TXID:03X} RX=0x{RXID:03X}\n"
        f"Extended session response: {hexs(session)}\n"
        "Reading DID 0x01D0 repeatedly; press Ctrl+C to stop.\n"
        "Squib interpretations use the existing 1W500 mapping;\n"
        "verify against manufacturer definitions. Not a diagnosis.\n"
    )
    if not sys.stdout.isatty():
        print(header, flush=True)

    while True:
        response = request(iface, channel, TXID, RXID, b'\x22\x01\xD0',
                           timeout_ms=1000, expected_prefix=b'\x62\x01\xD0')
        label = f"[{datetime.now().isoformat(timespec='milliseconds')}] DID 0x01D0"
        if response is None:
            sample = f"{label}: no response"
        elif len(response) >= 3 and response[:2] == b'\x7F\x22':
            sample = (f"{label}: negative response {hexs(response)}"
                      f" (NRC 0x{response[2]:02X})")
        elif len(response) <= 3 or response[:3] != b'\x62\x01\xD0':
            sample = f"{label}: malformed or mismatched response {hexs(response)}"
        else:
            data = response[3:]
            sample = f"{label}: {hexs(data)}\n{decode_squibs_1w500(data)}"
        if sys.stdout.isatty():
            print(f"\x1b[H\x1b[2J{header}\n{sample}", flush=True)
        else:
            print(sample, flush=True)
        time.sleep(0.5)


def main():
    ifaces = get_interfaces()
    if not ifaces:
        print("No J2534 interface found in registry.")
        return 1

    name, path = next(iter(ifaces.items()))
    print(f"Using J2534 interface: {name}")
    print(f"  DLL: {path}")
    iface = load_interface(path)
    try:
        device_id = iface.PassThruOpen()
        try:
            channel = iface.PassThruConnect(
                device_id=device_id, protocol=ProtocolID.ISO15765,
                flags=0, baud=500000,
            )
            try:
                print(f"Connected (ISO15765 @ 500 kbps)"
                      f" TX=0x{TXID:03X} RX=0x{RXID:03X}")
                fid = setup_flow_filter(iface, channel, TXID, RXID)
                try:
                    return stream_live_data(iface, channel)
                finally:
                    iface.PassThruStopMsgFilter(channel_id=channel, filter_id=fid)
            finally:
                iface.PassThruDisconnect(channel_id=channel)
        finally:
            iface.PassThruClose(device_id=device_id)
    except KeyboardInterrupt:
        print("\nLive reading stopped.")
        return 0


if __name__ == '__main__':
    sys.exit(main())
