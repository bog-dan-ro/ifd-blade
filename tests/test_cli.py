#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-or-later
"""APDU file parsing/framing before any hardware access; /dev/null is rejected."""
import pathlib
import subprocess
import sys
import tempfile

cli = pathlib.Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory(prefix="bladesc-cli-") as directory:
    path = pathlib.Path(directory) / "apdu.hex"
    def run(content, expected):
        path.write_bytes(content)
        result = subprocess.run([str(cli), "apdu", "--device", "/dev/null", "@"+str(path)], capture_output=True)
        assert result.returncode == expected, (result.returncode, result.stderr)
        if expected == 1:
            assert b"adapter:" in result.stderr
        else:
            assert b"adapter:" not in result.stderr
    command = bytes.fromhex("00da000000ffff") + bytes(i & 255 for i in range(65535)) + b"\0\0"
    assert len(command) == 65544
    run(("\n".join(command[i:i+32].hex(" ") for i in range(0,len(command),32))+"\n").encode(), 1)
    run(b"00 b0 00 00 00 01 00\r\n", 1)
    run(b"00 b0 00 00 00 0", 2)
    run(b"00 b0 00 00\x00 00", 2)
    run(b" " * (65544*4+1), 2)
    run(b"00 da 00 00 01 00 01", 2)  # short case4 without explicit GET RESPONSE
print("PASS: CLI maximum extended APDU via file, whitespace, malformed/NUL/oversized file rejection before hardware")

for arguments, expected in [
    (["--protocol", "t1", "00a40400010004"], 1),
    (["--protocol", "t1", "--ifsd", "254", "00a40400010004"], 1),
    (["--protocol", "t1", "--get-response", "00a40400010004"], 2),
    (["--protocol", "t1", "--correct-le", "00c0000000"], 2),
    (["--ifsd", "254", "00a40000"], 2),
    (["--protocol", "t1", "--ifsd", "255", "00a40000"], 2),
    (["--protocol", "t2", "00a40000"], 2),
]:
    result = subprocess.run([str(cli), "apdu", "--device", "/dev/null", *arguments], capture_output=True)
    assert result.returncode == expected, (arguments, result.stderr)
    assert (b"adapter:" in result.stderr) == (expected == 1)
print("PASS: CLI T1 case4, IFS limits, incompatible mapping flags and unknown protocols rejected before hardware")
