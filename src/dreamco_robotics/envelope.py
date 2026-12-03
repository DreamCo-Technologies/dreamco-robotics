"""HMAC-authenticated Buddy mission envelopes for robotics planning jobs."""
from __future__ import annotations
from dataclasses import asdict, dataclass
import hashlib, hmac, json
from typing import Any
SCHEMA = "dreamco.buddy_envelope.v1"
@dataclass(frozen=True)
class BuddyEnvelope:
    task_id: str
    target_repository: str
    objective: str
    issued_at: str
    inputs: dict[str, Any]
    signature: str = ""
    schema: str = SCHEMA
def _canonical(envelope: BuddyEnvelope) -> bytes:
    payload = asdict(envelope); payload.pop("signature", None)
    return json.dumps(payload, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()
def sign_envelope(envelope: BuddyEnvelope, key: bytes) -> BuddyEnvelope:
    if not key: raise ValueError("A non-empty HMAC key is required")
    signature = hmac.new(key, _canonical(envelope), hashlib.sha256).hexdigest()
    return BuddyEnvelope(**{**asdict(envelope), "signature": signature})
def verify_envelope(envelope: BuddyEnvelope, key: bytes, expected_repository: str) -> bool:
    if not key or envelope.schema != SCHEMA or envelope.target_repository != expected_repository: return False
    expected = hmac.new(key, _canonical(envelope), hashlib.sha256).hexdigest()
    return hmac.compare_digest(expected, envelope.signature)
