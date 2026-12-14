"""Whole-PNG check for the dev tools that read the app's screenshots (WIs 3068, 3069).

Bevy's `save_to_disk` creates the file before it encodes, so a capture that exists can still be
empty or a prefix of the image; only the PNG's own structure says the write has finished.

Stdlib only.
"""

import zlib

PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


def png_whole(data):
    """True when data is a PNG written to the end: the signature, then chunks whose CRCs match,
    ending with IEND exactly at the end of data."""
    if not data.startswith(PNG_SIGNATURE):
        return False
    pos = len(PNG_SIGNATURE)
    while pos + 12 <= len(data):
        length = int.from_bytes(data[pos:pos + 4], "big")
        end = pos + 12 + length
        if end > len(data):
            return False
        kind = data[pos + 4:pos + 8]
        crc = int.from_bytes(data[end - 4:end], "big")
        if zlib.crc32(data[pos + 4:end - 4]) != crc:
            return False
        if kind == b"IEND":
            return end == len(data)
        pos = end
    return False
