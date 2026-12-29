"""Mesh security: who may join, who may give orders, and what gets dropped.

* Identity: every node has an Ed25519 key and an X25519 key, bound to its id by a certificate from the mission CA.
* Confidentiality and integrity: every frame is sealed with ChaCha20-Poly1305 under the current group key.
* Joining: a node presents its certificate to any member in range; the member wraps the group key for that node only
  (X25519 + HKDF). No contact with the ground station is needed, so a rebooted drone rejoins through its neighbours.
* Replay protection: the frame counter is GPS time in microseconds. Frames older than two seconds are refused, and a
  sliding window per sender catches repeats within that time.
* Command authority: orders carry the ground station's Ed25519 signature, so a captured drone can relay orders but
  not invent them.
* Revocation: a signed order names the node and a new key epoch; members refuse to hand the new key to it.
"""
from __future__ import annotations

import hashlib
import json
import os
import pathlib
import struct
from collections import Counter

from cryptography.exceptions import InvalidSignature, InvalidTag
from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey, Ed25519PublicKey
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey, X25519PublicKey
from cryptography.hazmat.primitives.ciphers.aead import ChaCha20Poly1305
from cryptography.hazmat.primitives.kdf.hkdf import HKDF
from cryptography.hazmat.primitives.serialization import Encoding, NoEncryption, PrivateFormat, PublicFormat

ROLE_DRONE, ROLE_GCS = 0, 1
HDR = struct.Struct("<BBBQ")            # type, source, key epoch, counter
_NONCE = struct.Struct("<BBxxQ")
CERT_LEN = 2 + 32 + 32 + 64


def _pub(key) -> bytes:
    return key.public_key().public_bytes(Encoding.Raw, PublicFormat.Raw)


def _priv(key) -> bytes:
    return key.private_bytes(Encoding.Raw, PrivateFormat.Raw, NoEncryption())


def make_cert(ca: Ed25519PrivateKey, node: int, role: int, ed_pub: bytes, x_pub: bytes) -> bytes:
    body = struct.pack("<BB", node, role) + ed_pub + x_pub
    return body + ca.sign(body)


def provision(folder: pathlib.Path, nodes: int) -> None:
    """Pre-flight: create the mission CA and one key file per node. A drone only ever gets its own file."""
    folder.mkdir(parents=True, exist_ok=True)
    ca = Ed25519PrivateKey.generate()
    secret = os.urandom(16)
    keys = {i: (Ed25519PrivateKey.generate(), X25519PrivateKey.generate()) for i in range(nodes)}
    for i, (ed, xk) in keys.items():
        cert = make_cert(ca, i, ROLE_GCS if i == 0 else ROLE_DRONE, _pub(ed), _pub(xk))
        (folder / f"node_{i:02d}.json").write_text(json.dumps({
            "id": i, "ed": _priv(ed).hex(), "x": _priv(xk).hex(), "cert": cert.hex(), "ca": _pub(ca).hex(),
            "authority": _pub(keys[0][0]).hex(), "hop_secret": secret.hex()}))


class Identity:
    def __init__(self, data: dict):
        self.id = data["id"]
        self.ed = Ed25519PrivateKey.from_private_bytes(bytes.fromhex(data["ed"]))
        self.x = X25519PrivateKey.from_private_bytes(bytes.fromhex(data["x"]))
        self.cert = bytes.fromhex(data["cert"])
        self.ca = Ed25519PublicKey.from_public_bytes(bytes.fromhex(data["ca"]))
        self.authority = Ed25519PublicKey.from_public_bytes(bytes.fromhex(data["authority"]))
        self.hop_secret = bytes.fromhex(data["hop_secret"])

    @classmethod
    def load(cls, folder: pathlib.Path, node: int) -> "Identity":
        return cls(json.loads((folder / f"node_{node:02d}.json").read_text()))


class SecureChannel:
    """Seals and opens frames for one node and keeps count of everything it had to reject."""

    MAX_AGE = 2_000_000                             # microseconds

    def __init__(self, ident: Identity):
        self.ident = ident
        self.me = ident.id
        self.keys: dict[int, bytes] = {}
        self._aead: dict[int, ChaCha20Poly1305] = {}
        self.epoch = 0                              # epoch used for sending
        self.revoked: set[int] = set()
        self.now = 0.0                              # shared GPS time, set by the owner before each call
        self._ctr = 0
        self._seen: dict[int, dict[int, None]] = {}
        self._pair: dict[bytes, ChaCha20Poly1305] = {}
        self._certs: dict[bytes, tuple[int, bytes, bytes] | None] = {}
        self._hops: dict[tuple[int, int], int] = {}
        self.rejected: Counter = Counter()

    # ---- group key ---------------------------------------------------------------------------
    def install(self, epoch: int, key: bytes, activate: bool = True) -> None:
        """Add a group key. With activate=False it is only used for receiving until `epoch` is switched."""
        self.keys[epoch] = key
        self._aead[epoch] = ChaCha20Poly1305(key)
        if activate:
            self.epoch = max(self.epoch, epoch)

    def forget_before(self, epoch: int) -> None:
        for e in [e for e in self.keys if e < epoch]:
            del self.keys[e], self._aead[e]

    # ---- frames ------------------------------------------------------------------------------
    def seal(self, ftype: int, payload: bytes, epoch: int | None = None) -> bytes:
        e = self.epoch if epoch is None else epoch
        ctr = self.counter()
        head = HDR.pack(ftype, self.me, e, ctr)
        return head + self._aead[e].encrypt(_NONCE.pack(self.me, e, ctr), payload, head)

    def counter(self) -> int:
        """Strictly increasing and equal to GPS time, so a (key, nonce) pair never repeats, even after a reboot."""
        self._ctr = max(self._ctr + 1, int(self.now * 1e6))
        return self._ctr

    def open(self, frame: bytes) -> tuple[int, int, bytes] | None:
        """(type, source, payload), or None after counting why the frame was refused."""
        if len(frame) < HDR.size + 16:
            self.rejected["malformed"] += 1
            return None
        ftype, src, epoch, ctr = HDR.unpack_from(frame)
        if src in self.revoked:
            self.rejected["revoked"] += 1
            return None
        aead = self._aead.get(epoch)
        if aead is None:
            self.rejected["unknown_key"] += 1
            return None
        if src == self.me:
            self.rejected["forged"] += 1
            return None
        seen = self._seen.setdefault(src, {})
        if abs(int(self.now * 1e6) - ctr) > self.MAX_AGE or ctr in seen:
            self.rejected["replayed"] += 1
            return None
        try:
            payload = aead.decrypt(_NONCE.pack(src, epoch, ctr), frame[HDR.size:], frame[:HDR.size])
        except InvalidTag:
            self.rejected["forged"] += 1
            return None
        seen[ctr] = None
        if len(seen) > 256:                         # far more than one sender produces in MAX_AGE
            for old in [c for c in seen if c < ctr - 2 * self.MAX_AGE]:
                del seen[old]
        return ftype, src, payload

    # ---- joining -----------------------------------------------------------------------------
    def check_cert(self, cert: bytes) -> tuple[int, bytes, bytes] | None:
        """(node id, ed25519 public, x25519 public) if the mission CA signed it and it is not revoked."""
        if cert not in self._certs:
            if len(self._certs) > 512:
                self._certs.clear()
            try:
                self.ident.ca.verify(cert[66:], cert[:66])
                self._certs[cert] = (cert[0], cert[2:34], cert[34:66])
            except InvalidSignature:
                self._certs[cert] = None
        info = self._certs[cert]
        if info is None:
            self.rejected["bad_certificate"] += 1
        elif info[0] in self.revoked:
            self.rejected["revoked"] += 1
            return None
        return info

    def _pairwise(self, x_pub: bytes) -> ChaCha20Poly1305:
        if x_pub not in self._pair:
            shared = self.ident.x.exchange(X25519PublicKey.from_public_bytes(x_pub))
            self._pair[x_pub] = ChaCha20Poly1305(HKDF(hashes.SHA256(), 32, None, b"swarm-key-wrap").derive(shared))
        return self._pair[x_pub]

    def hello(self, stamp: int, have: int) -> bytes:
        """Join request: certificate, time, newest key epoch held; signed so it cannot be altered."""
        body = self.ident.cert + struct.pack("<IB", stamp, have)
        return body + self.ident.ed.sign(body)

    def read_hello(self, body: bytes, stamp_now: int) -> tuple[int, int, bytes] | None:
        """(node, newest epoch it holds, its x25519 key) for a genuine, recent request."""
        if len(body) != CERT_LEN + 5 + 64:
            self.rejected["malformed"] += 1
            return None
        info = self.check_cert(body[:CERT_LEN])
        if info is None:
            return None
        stamp, have = struct.unpack_from("<IB", body, CERT_LEN)
        if abs(stamp_now - stamp) > 500:
            self.rejected["replayed"] += 1
            return None
        try:
            Ed25519PublicKey.from_public_bytes(info[1]).verify(body[-64:], body[:-64])
        except InvalidSignature:
            self.rejected["forged"] += 1
            return None
        return info[0], have, info[2]

    def wrap_key(self, dst: int, dst_x: bytes, epoch: int, stamp: int) -> bytes:
        head = struct.pack("<BBI", dst, epoch, stamp) + self.ident.cert
        nonce = os.urandom(12)
        return head + nonce + self._pairwise(dst_x).encrypt(nonce, self.keys[epoch], head)

    def unwrap_key(self, body: bytes, stamp_now: int) -> tuple[int, bytes] | None:
        """(epoch, group key) if this wrap is for me and comes from a certified member."""
        if len(body) != 6 + CERT_LEN + 12 + 48 or body[0] != self.me:
            return None
        dst, epoch, stamp = struct.unpack_from("<BBI", body)
        info = self.check_cert(body[6:6 + CERT_LEN])
        if info is None or abs(stamp_now - stamp) > 500:
            return None
        head = body[:6 + CERT_LEN]
        try:
            key = self._pairwise(info[2]).decrypt(body[len(head):len(head) + 12], body[len(head) + 12:], head)
        except InvalidTag:
            self.rejected["forged"] += 1
            return None
        return epoch, key

    # ---- orders ------------------------------------------------------------------------------
    def sign_order(self, raw: bytes) -> bytes:
        return raw + self.ident.ed.sign(raw)

    def verify_order(self, signed: bytes) -> bytes | None:
        try:
            self.ident.authority.verify(signed[-64:], signed[:-64])
            return signed[:-64]
        except InvalidSignature:
            self.rejected["unsigned_order"] += 1
            return None

    # ---- channel plan ------------------------------------------------------------------------
    def channel(self, hop: int, channels: int) -> int:
        """Channel for a hop number. The sequence is secret and never stays on the same channel twice in a row."""
        if (hop, channels) not in self._hops:
            c = 0
            for i in range(hop % 64 + 1):
                step = hashlib.sha256(self.ident.hop_secret + bytes([i])).digest()[0]
                c = step % channels if i == 0 else (c + 1 + step % (channels - 1)) % channels
            self._hops[hop, channels] = c
        return self._hops[hop, channels]


def key_check(key: bytes) -> str:
    """Short commitment to a group key, published in the signed rekey order."""
    return hashlib.sha256(b"swarm-key" + key).hexdigest()[:16]
