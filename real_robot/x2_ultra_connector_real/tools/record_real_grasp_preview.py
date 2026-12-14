"""Read-only recording from the panel camera, with source IDs and timestamps."""
import argparse
import json
from pathlib import Path
import time
import tempfile
import urllib.request
import cv2
import numpy as np


def encode(output,rows=None):
    output=Path(output)
    if rows is None:rows=json.loads((output/'frames.json').read_text())
    def read(row):
        return cv2.imdecode(np.frombuffer((output/row['file']).read_bytes(),np.uint8),cv2.IMREAD_COLOR)
    if not rows:return
    first=read(rows[0]);height,width=first.shape[:2]
    with tempfile.TemporaryDirectory(prefix='x2_video_') as temp:
        target=Path(temp)/'preview.mp4'
        writer=cv2.VideoWriter(str(target),cv2.VideoWriter_fourcc(*'mp4v'),4,(width,height))
        if not writer.isOpened():raise RuntimeError('Video encoder unavailable')
        try:
            for i in range(int(rows[-1]['elapsed_s']*4)+1):
                row=min(rows,key=lambda row:abs(row['elapsed_s']-i/4));image=read(row)
                cv2.putText(image,f't={i/4:.2f}s',(15,28),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,180,255),2);writer.write(image)
        finally:writer.release()
        (output/'preview.mp4').write_bytes(target.read_bytes())


def record(output, duration):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    start=time.monotonic();seen=set();rows=[]
    while time.monotonic()-start<duration and not (output/'STOP').exists():
        try:
            with urllib.request.urlopen('http://127.0.0.1:8765/api/camera/state',timeout=2) as r:state=json.load(r)
            frame=state.get('rgb')
            if frame and frame['fresh'] and frame['id'] not in seen:
                with urllib.request.urlopen('http://127.0.0.1:8765/api/camera/frame/'+frame['id'],timeout=2) as r:data=r.read()
                name=f'{len(rows):05d}.jpg';(output/name).write_bytes(data);seen.add(frame['id'])
                rows.append(dict(file=name,elapsed_s=time.monotonic()-start,source_ns=frame['source_ns'],source_id=frame['id']))
        except Exception as error:
            print(type(error).__name__,flush=True)
        time.sleep(.25)
    (output/'frames.json').write_text(json.dumps(rows,indent=2),encoding='utf8')
    encode(output,rows)
    print(json.dumps(dict(frames=len(rows),output=str(output))),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--duration',type=float,default=180);p.add_argument('--encode-only',action='store_true')
    a=p.parse_args()
    if a.encode_only:encode(a.output)
    else:record(a.output,a.duration)
