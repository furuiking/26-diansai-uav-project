import unittest

from car_serial_bridge.protocol import FrameError, crc16_modbus, decode_frame, encode_frame


class ProtocolTest(unittest.TestCase):
    def test_reference_vectors(self):
        vectors = {
            b"CAR,0001,MISSION,1": 0x2FDA,
            b"RPI,0001,ACK,MISSION:1": 0x4F9A,
            b"RPI,0001,READY,MISSION:1": 0x7AA1,
            b"CAR,0004,POS,A": 0xE867,
        }
        for body, expected in vectors.items():
            self.assertEqual(crc16_modbus(body), expected)

    def test_round_trip(self):
        encoded = encode_frame("CAR", 1, "MISSION", "1")
        decoded = decode_frame(encoded)
        self.assertEqual((decoded.source, decoded.sequence, decoded.message_type, decoded.value),
                         ("CAR", 1, "MISSION", "1"))

    def test_bad_crc_is_rejected(self):
        with self.assertRaises(FrameError) as context:
            decode_frame(b"$CAR,0001,MISSION,1*0000\r\n")
        self.assertEqual(context.exception.reason, "CRC")


if __name__ == "__main__":
    unittest.main()
