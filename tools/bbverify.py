"""Verify a Blackwing black-box log: every record's SHA-256 must chain to the previous one.

    python tools/bbverify.py blackbox.log
    python tools/bbverify.py blackbox.log --head HASH

--head: the hash of the guard's latest record, as the running guard reports it (the second field
of 'blackbox_head' in /dev/guard/state). A chain only proves that what is there is in order: a
log cut short at the end still verifies. With --head, the log must reach that record.

Each line: seq|utc|sim_t|event|detail|prev_hash|hash, where
hash = sha256(prev_hash + "|" + "seq|utc|sim_t|event|detail").
Any edited, inserted or deleted record breaks the chain from that point on.
"""
import hashlib
import sys


def verify(path, head=None):
    prev = None
    reached = head is None
    n = 0
    for lineno, line in enumerate(open(path, encoding="utf-8"), 1):
        line = line.rstrip("\n")
        if not line or line.startswith("#"):
            continue
        parts = line.split("|")
        if len(parts) < 7:
            return False, f"line {lineno}: malformed"
        body, prev_hash, digest = "|".join(parts[:-2]), parts[-2], parts[-1]
        if prev is not None and prev_hash != prev:
            return False, f"line {lineno}: chain broken (record {parts[0]} does not follow the previous one)"
        if hashlib.sha256(f"{prev_hash}|{body}".encode()).hexdigest() != digest:
            return False, f"line {lineno}: record {parts[0]} was modified"
        prev = digest
        reached = reached or digest == head
        n += 1
    if not reached:
        return False, f"{n} records, chain intact, but the log does not reach the guard's latest record {head[:16]}: cut short"
    return True, f"{n} records, chain intact, last hash {prev[:16] if prev else '-'}"


if __name__ == "__main__":
    args = sys.argv[1:]
    head = args[args.index("--head") + 1] if "--head" in args else None
    ok, msg = verify(args[0], head)
    print(("OK   " if ok else "FAIL ") + msg)
    sys.exit(0 if ok else 1)
