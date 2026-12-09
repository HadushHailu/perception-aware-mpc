"""Byte-verified, self-contained episode archives; never delete source evidence."""
import hashlib
import json
from pathlib import Path
import tarfile


def digest(stream):
    h=hashlib.sha256()
    for block in iter(lambda:stream.read(1024*1024),b''):h.update(block)
    return h.hexdigest()


def file_hash(path):
    with Path(path).open('rb') as stream:return digest(stream)


def verify_archive(archive, manifest):
    with tarfile.open(archive,'r:gz') as bundle:
        members=bundle.getmembers()
        if len(members)!=len(manifest) or {m.name for m in members}!=set(manifest):
            raise ValueError('Archive member list differs')
        for member in members:
            if not member.isfile() or member.name.startswith('/') or '..' in Path(member.name).parts:
                raise ValueError('Unsafe archive member')
            with bundle.extractfile(member) as stream:
                if digest(stream)!=manifest[member.name]:raise ValueError('Archive byte checksum differs')
    return True


def pack_verified(source, destination):
    source,destination=Path(source).resolve(),Path(destination).resolve()
    if destination.is_relative_to(source):raise ValueError('Archive must be outside source')
    if destination.exists():raise FileExistsError(destination)
    paths=sorted(source.rglob('*'))
    if any(p.is_symlink() for p in paths):raise ValueError('Symlinks are not episode files')
    manifest={str(p.relative_to(source)):file_hash(p) for p in paths if p.is_file()}
    if not manifest:raise ValueError('Empty episode')
    temporary=destination.with_name(destination.name+'.partial')
    with temporary.open('xb') as stream:
        with tarfile.open(fileobj=stream,mode='w:gz',compresslevel=6) as bundle:
            for name in manifest:bundle.add(source/name,arcname=name,recursive=False)
    verify_archive(temporary,manifest)
    if any(file_hash(source/name)!=h for name,h in manifest.items()):raise ValueError('Source changed during archive')
    # Same-directory link is atomic and refuses an existing destination.
    import os
    os.link(temporary,destination)
    temporary.unlink()
    receipt=dict(verified=True,archive_sha256=file_hash(destination),archive_bytes=destination.stat().st_size,
        source_bytes=sum((source/n).stat().st_size for n in manifest),files=manifest,source_retained=True)
    with destination.with_name(destination.name+'.json').open('x') as stream:json.dump(receipt,stream,indent=2)
    return receipt
