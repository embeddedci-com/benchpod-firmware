"""Add per-board management credentials to the unused part of a setup partition."""
import argparse
import datetime
import os
from pathlib import Path
import re
import struct
import tempfile

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID

DER = serialization.Encoding.DER


def issue(name, role=None, issuer=None):
    key = ec.generate_private_key(ec.SECP256R1())
    subject = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, name)])
    signer, parent = issuer if issuer else (key, None)
    cert = (x509.CertificateBuilder().subject_name(subject)
            .issuer_name(parent.subject if parent else subject)
            .public_key(key.public_key()).serial_number(x509.random_serial_number())
            .not_valid_before(datetime.datetime(1970, 1, 1))
            .not_valid_after(datetime.datetime(2056, 1, 1))
            .add_extension(x509.BasicConstraints(ca=role is None, path_length=None), critical=True))
    if role:
        cert = cert.add_extension(x509.ExtendedKeyUsage([role]), critical=True)
    if role == ExtendedKeyUsageOID.SERVER_AUTH:
        cert = cert.add_extension(x509.SubjectAlternativeName([x509.DNSName(name)]), critical=False)
    return key, cert.sign(signer, hashes.SHA256())


def private(key, encoding):
    return key.private_bytes(encoding, serialization.PrivateFormat.TraditionalOpenSSL,
                             serialization.NoEncryption())


def provision(directory):
    binary = directory / "setup.bin"
    data = binary.read_bytes()
    if len(data) != 4096 or not re.fullmatch(rb"BPS1[0-9a-f]{26}", data[:30]):
        raise ValueError("Invalid setup partition")
    if data[32:36] == b"TLS1":
        return
    if data[32:] != b"\xff" * (4096 - 32):
        raise ValueError("Unexpected data in setup partition")
    name = "benchpod-bridge-" + data[4:10].decode() + ".local"
    # Require client certificates without issuing any factory administrator key.
    ca = issue(name + " management CA")
    server, server_cert = issue(name, ExtendedKeyUsageOID.SERVER_AUTH)
    parts = (server_cert.public_bytes(DER), private(server, DER), ca[1].public_bytes(DER))
    payload = data[:32] + struct.pack("<4sHHH", b"TLS1", *map(len, parts)) + b"".join(parts)
    if len(payload) > 32 + 2048:
        raise ValueError("Identity exceeds setup partition")
    with tempfile.NamedTemporaryFile(dir=directory, delete=False) as tmp:
        tmp.write(payload.ljust(4096, b"\xff"))
    os.replace(tmp.name, binary)


if __name__ == "__main__":
    os.umask(0o077)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    provision(parser.parse_args().directory)
