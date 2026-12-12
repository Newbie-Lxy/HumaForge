"""Use an exact local copy when a native USD resolver stalls on a remote URL."""
import hashlib,json
from pathlib import Path


def cached_native_resource(source_url, cache_root):
    for manifest in sorted(Path(cache_root).glob('*/manifest.json')):
        record=json.loads(manifest.read_text())
        if record.get('source_url')!=source_url:continue
        for item in record['files']:
            path=(manifest.parent/item['relative_path']).resolve()
            if not path.is_relative_to(manifest.parent.resolve()):raise ValueError('Invalid native cache path')
            if hashlib.sha256(path.read_bytes()).hexdigest()!=item['sha256']:raise ValueError('Native cached resource changed: '+str(path))
        entry=next(i for i in record['files'] if i['source_url']==source_url)
        return str(manifest.parent/entry['relative_path']),record
    return source_url,None
