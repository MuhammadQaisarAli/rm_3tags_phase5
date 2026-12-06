"""Drop-in replacement for DJI's compiled `libmedia_codec` (no wheel for
Python >= 3.9). The robomaster SDK only needs H264Decoder.decode(bytes) ->
[(bgr_bytes, width, height, linesize), ...]; we do that with PyAV (FFmpeg).
Audio is not used by this package, so OpusDecoder is a no-op.
"""
try:
    import av
except ImportError:  # video unavailable, but marker/ToF/chassis still work
    av = None


class H264Decoder:
    def __init__(self):
        self._ctx = av.CodecContext.create("h264", "r") if av else None

    def decode(self, data):
        out = []
        if self._ctx is None or not data:
            return out
        try:
            for pkt in self._ctx.parse(bytes(data)):
                for fr in self._ctx.decode(pkt):
                    img = fr.to_ndarray(format="bgr24")
                    h, w = img.shape[:2]
                    out.append((img.tobytes(), w, h, w * 3))
        except Exception:  # corrupt packet at stream start: skip it
            pass
        return out


class OpusDecoder:
    def decode(self, data):
        return b""
