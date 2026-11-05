"""Decode isolated ESP-NOW picture payloads. Never generate replacement frames."""
import io
import sys
from functools import lru_cache
from PIL import Image


@lru_cache(maxsize=16)
def header(width, height, mode, quality):
    # Use libjpeg's standard Huffman and quantization tables for RFC 2435.
    out = io.BytesIO()
    Image.new("RGB", (width, height)).save(out, "JPEG", quality=quality,
                                           subsampling=1 if mode == 0 else 2)
    jpeg = out.getvalue()
    start = jpeg.index(b"\xff\xda") + 2
    return jpeg[:start + int.from_bytes(jpeg[start:start+2], "big")]


def decode(kind, data):
    if kind == 4:
        import av
        codec = av.CodecContext.create("h264", "r")
        frames = codec.decode(av.Packet(data)) + codec.decode(None)
        out = io.BytesIO()
        frames[0].to_image().save(out, "JPEG", quality=82)
        return out.getvalue()
    mode, q, w, h = data[4:8]
    if mode > 1 or not w or not h or (99 < q < 128):
        raise ValueError("Unsupported JPEG parameters")
    hdr = bytearray(header(w*8, h*8, mode, q if q < 128 else 75))
    start = 8
    if q >= 128:
        if data[9:12] != b"\0\0\x80" or len(data) <= 140:
            raise ValueError("Missing quantization tables")
        for table in range(2):
            pos = hdr.index(b"\xff\xdb\0C" + bytes([table])) + 5
            hdr[pos:pos+64] = data[12+64*table:76+64*table]
        start = 140
    return hdr + data[start:] + (b"" if data.endswith(b"\xff\xd9") else b"\xff\xd9")


if __name__ == "__main__":
    while True:
        meta = sys.stdin.buffer.read(3)
        if len(meta) != 3:
            break
        data = sys.stdin.buffer.read(int.from_bytes(meta[1:], "big"))
        try:
            jpg = decode(meta[0], data)
        except Exception as exc:
            print(exc, file=sys.stderr)
            jpg = b""
        sys.stdout.buffer.write(len(jpg).to_bytes(4, "big") + jpg)
        sys.stdout.buffer.flush()
