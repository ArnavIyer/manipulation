"""Send an explicit request to the locally supervised calibration recorder."""
import argparse
import json
from pathlib import Path
import time


def request(directory, rid, op, **kwargs):
    reply=directory/(rid+'_reply.json')
    if reply.exists() or (directory/'request.json').exists():
        raise RuntimeError('Request ID reused or a request is pending')
    temp=directory/(rid+'_request.tmp')
    temp.write_text(json.dumps(dict(id=rid,op=op,**kwargs)))
    temp.rename(directory/'request.json')
    if op=='finish':return
    deadline=time.monotonic()+100
    while not reply.exists():
        if time.monotonic()>deadline:raise RuntimeError('Request response timeout; investigate recorder, do not retry motion')
        time.sleep(.2)
    result=json.loads(reply.read_text())
    print(json.dumps(result),flush=True)
    if not result['ok']:raise RuntimeError(result['error'])
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory',type=Path)
    p.add_argument('id')
    p.add_argument('--target',nargs=6,type=float)
    p.add_argument('--finish',action='store_true')
    args=p.parse_args()
    if args.finish:request(args.directory,args.id,'finish')
    else:
        if args.target is not None:request(args.directory,args.id+'_move','move',target=args.target)
        request(args.directory,args.id+'_sample','sample',label=args.id)
