"""Read-only preview hashing cache; never used for execution or acceptance."""
import hashlib,time
from functools import lru_cache
from pathlib import Path

@lru_cache(maxsize=256)
def _hash(path, identity):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def verified_preview_hash(path):
    path=Path(path).resolve();s=path.stat()
    identity=(s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns)
    # Some mounted filesystems coalesce timestamps for immediate rewrites.
    # Only reuse hashes for files whose last change is outside that window.
    value=(hashlib.sha256(path.read_bytes()).hexdigest() if time.time()-max(s.st_mtime,s.st_ctime)<2 else _hash(str(path),identity))
    after=path.stat()
    if identity!=(after.st_dev,after.st_ino,after.st_size,after.st_mtime_ns,after.st_ctime_ns):
        raise ValueError('预览来源读取期间发生变化，请重试')
    return value
