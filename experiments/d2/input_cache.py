"""Volatile read-only input cache; source remains on external storage, no CUDA in owner."""
import hashlib,json,os,time
from multiprocessing import shared_memory,resource_tracker
from pathlib import Path
import numpy as np


def create(dataset,out):
    import psutil
    dataset=Path(dataset);manifest=json.loads((dataset/'manifest.json').read_text())
    path=dataset/'images.npy';source=np.load(path,mmap_mode='r');shape=source.shape;dtype=source.dtype;size=source.nbytes;offset=source.offset;del source
    available=os.statvfs('/dev/shm');assert available.f_bavail*available.f_frsize>size+64*1024**2,'insufficient volatile shared-memory quota'
    assert psutil.virtual_memory().available>size+3*1024**3,'insufficient RAM with 3GiB reserve'
    handle=shared_memory.SharedMemory(create=True,size=size);begin=time.perf_counter();h=hashlib.sha256()
    try:
        with path.open('rb')as f:
            h.update(f.read(offset));position=0
            while position<size:
                data=f.read(min(32*1024**2,size-position));assert data
                h.update(data);handle.buf[position:position+len(data)]=data;position+=len(data)
            assert not f.read(1)
        assert h.hexdigest()==manifest['files']['images.npy']['sha256'],'source dataset image hash changed'
        result={'kind':'volatile_shared_memory','name':handle.name,'shape':list(shape),'dtype':dtype.str,'bytes':size,'source_path':str(path),'source_npy_sha256':h.hexdigest(),'preload_seconds':time.perf_counter()-begin,'owner_pid':os.getpid(),'minimum_RAM_reserve_bytes':3*1024**3,'timing':'complete disk read and hash before any GPU benchmark; input-copy preparation reported separately'}
        Path(out).write_text(json.dumps(result,indent=2)+'\n');return handle
    except BaseException:handle.close();handle.unlink();raise


def open_images(dataset,metadata=None):
    if metadata is None:return np.load(Path(dataset)/'images.npy',mmap_mode='r'),None
    meta=json.loads(Path(metadata).read_text());handle=shared_memory.SharedMemory(name=meta['name'])
    # This independent consumer must not unlink the owner's cache at process exit.
    resource_tracker.unregister(handle._name,'shared_memory')
    image=np.ndarray(meta['shape'],dtype=np.dtype(meta['dtype']),buffer=handle.buf);image.setflags(write=False)
    return image,handle
