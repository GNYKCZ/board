"""Check the portable bridge against the host DLL built by simulate.py."""

from binascii import crc_hqx
import ctypes as C
from pathlib import Path
import sys

from simulate import PeerBridge, load_firmware


def spi_frame(body):
    return body + crc_hqx(body, 0xffff).to_bytes(2, "big")


def check(output_dir):
    _, p1, _ = load_firmware(output_dir)
    bridge = PeerBridge(p1)
    lib = bridge.api
    receiver = C.byref(bridge.receivers[0])
    target = C.create_string_buffer(1458)
    packet = C.create_string_buffer(1470)

    def pack(epoch, sequence, frame):
        length = lib.PeerRadio_Pack(packet, len(packet), epoch, sequence, frame, len(frame))
        assert length == len(frame) + 12
        return packet.raw[:length]

    def receive(datagram, length):
        return lib.PeerRadio_Receive(receiver, datagram, len(datagram), target, length)

    first = spi_frame(b"\x03first")
    second = spi_frame(b"\x04second")
    wire1 = pack(17, 1, first)
    wire2 = pack(17, 2, second)
    lib.PeerRadio_Init(receiver, 17)
    assert receive(wire2, len(second)) == -1  # Out of order.
    assert receive(wire1, len(second)) == -1  # Current SPI receive length must match.
    corrupted = wire1[:-1] + bytes([wire1[-1] ^ 1])
    assert receive(corrupted, len(first)) == -1
    assert receive(wire1, len(first)) == 1 and target.raw[:len(first)] == first
    assert receive(wire1, len(second)) == 0  # Already delivered even if SPI is armed for later.
    assert receive(pack(17, 1, second), len(first)) == -1  # Sequence reuse with a different frame.
    assert receive(wire2, len(second)) == 1 and target.raw[:len(second)] == second
    assert receive(wire1, len(first)) == -1  # An older frame never reaches the owner.

    lib.PeerRadio_Init(receiver, 18)
    assert receive(wire1, len(first)) == -1  # Old epoch, even with sequence 1.
    assert receive(pack(18, 1, first), len(first)) == 1

    placeholder = spi_frame(bytes(105))
    assert lib.PeerRadio_Pack(packet, len(packet), 18, 2, placeholder, len(placeholder)) == 0
    assert lib.PeerRadio_MakePlaceholder(target, len(placeholder)) == 0
    assert target.raw[:len(placeholder)] == placeholder
    invalid = spi_frame(b"\0\x01")
    assert lib.PeerRadio_Pack(packet, len(packet), 18, 2, invalid, len(invalid)) == -1
    largest = spi_frame(b"\x02" + bytes(1455))
    assert len(pack(18, 2, largest)) == 1470
    assert lib.PeerRadio_Pack(packet, len(packet), 18, 2, largest + b"\0", len(largest) + 1) == -1

    assert lib.PeerRadio_RetryFits(1000, 9000, 7999, 0) == 1
    assert lib.PeerRadio_RetryFits(1000, 9000, 8000, 0) == 0
    assert lib.PeerRadio_RetryFits(9000, 9000, 0, 0) == 0
    assert lib.PeerRadio_RetryFits(9001, 9000, 0, 0) == 0
    assert lib.PeerRadio_RetryFits(1000, 9000, 1, 1) == 0
    print("PASS: SPI placeholder, v2 frame size, CRC, epoch, duplicate, ordering, and strict retry budget")


if __name__ == "__main__":
    check(Path(sys.argv[1]).resolve())
