"""Download the X5 test clip from GitHub Releases into tests/data/ and check its SHA-256."""
import hashlib
import os
import sys
import urllib.request

URL = "https://github.com/Kvazemorda/insv-stabilize/releases/download/test-clip-v1/x5_test_10s.insv"
SHA256 = "434c2b600780f4c59564c9e8b1ae4bf379b92b3fbd24b003570085d6898f7afd"
DST = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "x5_test_10s.insv")


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def main():
    os.makedirs(os.path.dirname(DST), exist_ok=True)
    if not os.path.exists(DST):
        print("downloading", URL)
        urllib.request.urlretrieve(URL, DST + ".part")
        os.replace(DST + ".part", DST)
    got = sha256(DST)
    if got != SHA256:
        sys.exit(f"SHA-256 mismatch: {got}")
    print("ok", DST)


if __name__ == "__main__":
    main()
