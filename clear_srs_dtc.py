import sys
import time
from PyJ2534.PyJ2534 import get_interfaces, load_interface, ProtocolID
from read_ecu_dtc import hexs, request, setup_flow_filter
from read_srs_dtc import TXID, RXID


def clear_srs_dtcs(iface, channel):
    session = request(iface, channel, TXID, RXID, b'\x10\x03',
                      timeout_ms=1000, expected_prefix=b'\x50\x03')
    print(f"Session: {hexs(session) if session else 'no response'}")

    # Send 0x14 (ClearDiagnosticInformation)
    resp = request(iface, channel, TXID, RXID, b'\x14\xFF\xFF\xFF',
                   timeout_ms=3000, expected_prefix=b'\x54')
    if resp is None:
        print("Clear (0x14): no response.")
        return 1
    if resp[:1] == b'\x54':
        print("SRS DTC memory cleared (0x54).")
        time.sleep(0.5)
        return 0
    print(f"Clear rejected: {hexs(resp)}")
    return 1


def main():
    ifaces = get_interfaces()
    if not ifaces:
        print("No J2534 interface found in registry.")
        return 1
    _, path = next(iter(ifaces.items()))
    iface = load_interface(path)
    device_id = iface.PassThruOpen()
    try:
        channel = iface.PassThruConnect(
            device_id=device_id, protocol=ProtocolID.ISO15765,
            flags=0, baud=500000,
        )
        try:
            fid = setup_flow_filter(iface, channel, TXID, RXID)
            try:
                return clear_srs_dtcs(iface, channel)
            finally:
                iface.PassThruStopMsgFilter(channel_id=channel, filter_id=fid)
        finally:
            iface.PassThruDisconnect(channel_id=channel)
    finally:
        iface.PassThruClose(device_id=device_id)


if __name__ == '__main__':
    sys.exit(main())
