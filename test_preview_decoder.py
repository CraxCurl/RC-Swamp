import io
import unittest
from fractions import Fraction

import av
from PIL import Image

from lib.decode import decode


class PreviewTests(unittest.TestCase):
    def test_explicit_quantization(self):
        image = Image.new("RGB", (64, 48), "purple")
        buffer = io.BytesIO()
        image.save(buffer, "JPEG", quality=84, subsampling=1)
        jpeg = buffer.getvalue()
        data = bytearray([0, 0, 0, 0, 0, 255, 8, 6, 0, 0, 0, 128])
        for table in range(2):
            pos = jpeg.index(bytes([255, 219, 0, 67, table])) + 5
            data.extend(jpeg[pos:pos+64])
        data.extend(jpeg[jpeg.index(bytes([255, 218]))+14:-2])
        self.assertEqual(decode(3, bytes(data)), jpeg)

    def test_bad_tables(self):
        with self.assertRaises(ValueError):
            decode(3, bytes([0, 0, 0, 0, 1, 255, 40, 22, 0, 0, 0, 128]))

    def test_avc_in_band_idr(self):
        if "libx264" not in av.codecs_available:
            self.skipTest("H.264 test encoder unavailable")
        encoder = av.CodecContext.create("libx264", "w")
        encoder.width, encoder.height = 160, 96
        encoder.pix_fmt = "yuv420p"
        encoder.time_base = Fraction(1, 25)
        frame = av.VideoFrame.from_image(Image.new("RGB", (160, 96), "red"))
        packets = encoder.encode(frame) + encoder.encode(None)
        jpeg = decode(4, bytes(packets[0]))
        with Image.open(io.BytesIO(jpeg)) as decoded:
            self.assertEqual(decoded.size, (160, 96))
            self.assertGreater(decoded.getpixel((10, 10))[0], 230)
