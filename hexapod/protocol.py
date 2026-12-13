"""Fixed 47-byte little-endian frame: magic, kind, seq, 18 uint16, CRC32."""
import struct
import zlib

MAGIC = b'YH'
SIZE = 47
ARM, TARGET, DISARM, OPEN_LOOP_ARM, STATUS = 1, 2, 3, 5, 128
GRIPPER = 4


def encode(kind, seq, values=None):
    values = [0]*18 if values is None else values
    body = struct.pack('<BI18H', kind, seq & 0xffffffff, *values)
    return MAGIC + body + struct.pack('<I', zlib.crc32(body))


class Decoder:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        result = []
        while len(self.buffer) >= SIZE:
            if self.buffer[:2] != MAGIC:
                del self.buffer[0]
                continue
            packet = bytes(self.buffer[:SIZE])
            if zlib.crc32(packet[2:-4]) != struct.unpack('<I', packet[-4:])[0]:
                del self.buffer[0]
                continue
            result.append(struct.unpack('<BI18H', packet[2:-4]))
            del self.buffer[:SIZE]
        return result


def newer(a, b):
    return 0 < ((a-b) & 0xffffffff) < 0x80000000
