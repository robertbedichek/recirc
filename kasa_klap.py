"""Minimal client for TP-Link Kasa devices on the local network.

Older Kasa plugs answer the open protocol on TCP 9999 (XOR "autokey" 171).  Newer ones (and older ones after a
firmware update) answer only KLAP: HTTP on port 80, a two-step handshake proving knowledge of an auth hash derived
from the owner's TP-Link account, then AES-128-CBC requests.  Only the hash is needed, never the password:
  v1: md5(md5(email) + md5(password))
  v2: sha256(sha1(email) + sha1(password))
AES runs through the openssl command, so no Python packages are needed.
"""

import hashlib
import http.client
import json
import os
import secrets
import socket
import struct
import subprocess

AUTH_FILE = os.path.expanduser("~/.config/recirc/kasa_auth")   # {"v1": hex, "v2": hex}; never the password


def auth_hashes(email, password):
    md5, sha1 = (lambda b: hashlib.md5(b).digest()), (lambda b: hashlib.sha1(b).digest())
    return {"v1": hashlib.md5(md5(email.encode()) + md5(password.encode())).hexdigest(),
            "v2": hashlib.sha256(sha1(email.encode()) + sha1(password.encode())).hexdigest()}


def load_auth():
    with open(AUTH_FILE) as f:
        return json.load(f)


# ----- the open protocol (TCP 9999) -----

def _xor(b, enc):
    k, out = 171, bytearray()
    for c in b:
        if enc:
            k ^= c
            out.append(k)
        else:
            out.append(k ^ c)
            k = c
    return bytes(out)


def legacy(ip, cmd, timeout=4):
    body = _xor(json.dumps(cmd).encode(), True)
    with socket.create_connection((ip, 9999), timeout) as s:
        s.sendall(struct.pack(">I", len(body)) + body)
        n = struct.unpack(">I", s.recv(4))[0]
        b = b""
        while len(b) < n:
            c = s.recv(4096)
            if not c:
                break
            b += c
    return json.loads(_xor(b, False))


# ----- KLAP (HTTP port 80) -----

def _post(ip, path, body, cookie=None, timeout=5):
    c = http.client.HTTPConnection(ip, 80, timeout=timeout)
    h = {"Content-Type": "application/octet-stream"}
    if cookie:
        h["Cookie"] = cookie
    c.request("POST", path, body, h)
    r = c.getresponse()
    data = r.read()
    set_cookie = r.getheader("Set-Cookie") or ""
    c.close()
    return r.status, data, set_cookie.split(";")[0] or cookie


def handshake1(ip):
    """(local_seed, remote_seed, server_hash, cookie)."""
    local = secrets.token_bytes(16)
    status, data, cookie = _post(ip, "/app/handshake1", local)
    if status != 200 or len(data) < 48:
        raise RuntimeError(f"{ip}: handshake1 HTTP {status}")
    return local, data[:16], data[16:48], cookie


def which_version(local, remote, server_hash, auth):
    """"v1" or "v2" if one of our hashes is the one the device holds, else None."""
    for v, ah in (("v2", bytes.fromhex(auth["v2"])), ("v1", bytes.fromhex(auth["v1"]))):
        expect = hashlib.sha256(local + remote + ah).digest() if v == "v2" else hashlib.sha256(local + ah).digest()
        if expect == server_hash:
            return v
    return None


def _aes(key, iv, data, decrypt=False):
    args = ["openssl", "enc", "-aes-128-cbc", "-K", key.hex(), "-iv", iv.hex()] + (["-d"] if decrypt else [])
    return subprocess.run(args, input=data, capture_output=True, check=True).stdout


class Klap:
    def __init__(self, ip, auth):
        self.ip = ip
        local, remote, server_hash, self.cookie = handshake1(ip)
        v = which_version(local, remote, server_hash, auth)
        if not v:
            raise PermissionError(f"{ip}: the device does not accept this Kasa login")
        ah = bytes.fromhex(auth[v])
        h2 = hashlib.sha256(remote + local + ah).digest() if v == "v2" else hashlib.sha256(remote + ah).digest()
        status, _, self.cookie = _post(ip, "/app/handshake2", h2, self.cookie)
        if status != 200:
            raise RuntimeError(f"{ip}: handshake2 HTTP {status}")
        seeds = local + remote + ah
        self.key = hashlib.sha256(b"lsk" + seeds).digest()[:16]
        ivseq = hashlib.sha256(b"iv" + seeds).digest()
        self.iv, self.seq = ivseq[:12], int.from_bytes(ivseq[-4:], "big", signed=True)
        self.sig = hashlib.sha256(b"ldk" + seeds).digest()[:28]
        self.version = v

    def request(self, cmd):
        self.seq += 1
        seqb = self.seq.to_bytes(4, "big", signed=True)
        ct = _aes(self.key, self.iv + seqb, json.dumps(cmd).encode())
        body = hashlib.sha256(self.sig + seqb + ct).digest() + ct
        status, data, _ = _post(self.ip, f"/app/request?seq={self.seq}", body, self.cookie)
        if status != 200:
            raise RuntimeError(f"{self.ip}: request HTTP {status}")
        return json.loads(_aes(self.key, self.iv + seqb, data[32:], decrypt=True))


def sysinfo(ip, auth=None):
    """get_sysinfo over whichever protocol the device speaks."""
    try:
        return legacy(ip, {"system": {"get_sysinfo": {}}}, timeout=3)["system"]["get_sysinfo"]
    except (OSError, ValueError):
        pass
    return Klap(ip, auth or load_auth()).request({"system": {"get_sysinfo": {}}})["system"]["get_sysinfo"]
