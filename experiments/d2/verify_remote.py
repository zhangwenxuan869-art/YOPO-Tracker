"""Read-only exact-commit download and streaming archive-member verification."""
import argparse,concurrent.futures,hashlib,json,tarfile,time,urllib.request,urllib.parse
from pathlib import Path,PurePosixPath


def digest(path):
    h=hashlib.sha256()
    with path.open('rb')as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()


def verify_tar(path):
    found={};manifest=None
    with tarfile.open(path,'r|xz')as tar:
        for member in tar:
            name=PurePosixPath(member.name)
            assert member.isfile()and not name.is_absolute()and '..'not in name.parts and member.name not in found
            reader=tar.extractfile(member);h=hashlib.sha256();size=0;data=[]
            for chunk in iter(lambda:reader.read(1024*1024),b''):
                h.update(chunk);size+=len(chunk)
                if member.name=='manifest.json':data.append(chunk)
            found[member.name]=(size,h.hexdigest())
            if member.name=='manifest.json':manifest=json.loads(b''.join(data))
    assert manifest is not None
    expected={r['member']:(r['bytes'],r['sha256'])for r in manifest['files']}
    assert set(found)==set(expected)|{'manifest.json'}
    assert all(found[name]==value for name,value in expected.items())
    return {'file':str(path),'members':len(found),'status':'PASS'}


def main():
    p=argparse.ArgumentParser();p.add_argument('--sha',required=True);p.add_argument('--manifest',required=True);p.add_argument('--out',required=True);a=p.parse_args()
    assert len(a.sha)==40 and all(c in '0123456789abcdef'for c in a.sha)
    out=Path(a.out);out.mkdir(parents=True,exist_ok=False);expected=json.loads(Path(a.manifest).read_text());results=[]
    def fetch(row):
        relative=PurePosixPath(row['path']);assert not relative.is_absolute()and '..'not in relative.parts
        path=out/relative;path.parent.mkdir(parents=True,exist_ok=True)
        url='https://raw.githubusercontent.com/zhangwenxuan869-art/YOPO-Tracker/'+a.sha+'/'+urllib.parse.quote(str(relative),safe='/')
        error=None
        for attempt in range(5):
            try:
                request=urllib.request.Request(url,headers={'User-Agent':'D2-evidence-verifier','Accept-Encoding':'identity'})
                with urllib.request.urlopen(request,timeout=60)as response,path.open('wb')as f:
                    assert response.status==200
                    for chunk in iter(lambda:response.read(1024*1024),b''):f.write(chunk)
                assert path.stat().st_size==row['bytes']and digest(path)==row['sha256']
                return {'path':row['path'],'bytes':row['bytes'],'sha256':row['sha256'],'status':'PASS'}
            except Exception as exc:
                error=str(exc)
                if attempt<4:time.sleep(2**attempt)
        raise RuntimeError(row['path']+': '+str(error))
    with concurrent.futures.ThreadPoolExecutor(max_workers=4)as executor:
        for result in executor.map(fetch,expected):results.append(result)
    archives=[]
    with concurrent.futures.ThreadPoolExecutor(max_workers=4)as executor:
        for result in executor.map(verify_tar,sorted(out.rglob('*.tar.xz'))):archives.append(result)
    report={'status':'PASS','commit':a.sha,'downloaded_files':len(results),'downloaded_bytes':sum(r['bytes']for r in results),'files':results,'archive_verification':archives,'D3_started':False}
    (out/'remote_verification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({k:v for k,v in report.items()if k not in ['files','archive_verification']},indent=2))

if __name__=='__main__':main()
