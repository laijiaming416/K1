"""Offline Matcha speech worker; default entry is inert."""
import argparse
import array
import json
import os
import re
import select
import subprocess
import sys
import tempfile
import time
import wave
import numpy as np
from pathlib import Path

ROOT=Path(__file__).resolve().parent

def valid_text(text):
    return (type(text) is str and 0<len(text.strip())<=128 and
            re.fullmatch(r'[\u4e00-\u9fff0-9，。！？、：；“”‘’（）,.!?%\s]+',text) is not None)

class Responses:
    def __init__(self,child):
        self.child=child
        self.buffer=bytearray()

    def receive(self,timeout):
        deadline=time.monotonic()+timeout
        while b'\n' not in self.buffer:
            remaining=deadline-time.monotonic()
            if remaining<=0 or not select.select([self.child.stdout],[],[],remaining)[0]:
                raise TimeoutError('matcha_timeout')
            block=os.read(self.child.stdout.fileno(),4096)
            if not block:raise RuntimeError('matcha_invalid_response')
            self.buffer.extend(block)
            if len(self.buffer)>262144:raise RuntimeError('matcha_response_buffer_limit')
        line,_,remaining=self.buffer.partition(b'\n')
        self.buffer=bytearray(remaining)
        if not line or len(line)>1024:raise RuntimeError('matcha_invalid_response')
        return line.decode('utf-8').split('\t')

def normalize(source):
    with wave.open(str(source),'rb') as w:
        params=w.getparams()
        if params.nchannels!=1 or params.sampwidth!=2 or not 8000<=params.framerate<=48000 or not 0<params.nframes/params.framerate<=45:raise ValueError('wav_format')
        data=w.readframes(params.nframes)
    if len(data)!=params.nframes*2:raise ValueError('truncated_audio')
    samples=np.frombuffer(data,dtype='<i2').astype(np.int32)
    peak=int(np.abs(samples).max(initial=0))
    if peak<10:raise ValueError('silent_audio')
    gain=min(16.,26214/peak)*.8
    output=np.clip(np.rint(samples.astype(np.float64)*gain),-32768,32767).astype('<i2').tobytes()
    cache=ROOT/'cache';cache.mkdir(exist_ok=True)
    fd,path=tempfile.mkstemp(prefix='matcha-',suffix='.wav',dir=cache)
    with open(fd,'wb',closefd=True) as f:
        with wave.open(f,'wb') as w:w.setparams(params);w.writeframes(output)
    return path

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--worker',action='store_true');args=parser.parse_args()
    if not args.worker:print('MATCHA_TTS_INERT');return 0
    (ROOT/'runs').mkdir(exist_ok=True)
    child=subprocess.Popen([str(ROOT/'matcha_worker')],cwd=ROOT,stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,bufsize=1)
    responses=Responses(child)
    try:
        row=responses.receive(90)
        if len(row)!=2 or row[0]!='READY':raise RuntimeError('matcha_startup_failed')
        print(json.dumps({'event':'tts_ready','load_s':float(row[1])}),flush=True)
        for line in sys.stdin:
            if len(line)>2000:raise ValueError('packet_length')
            packet=json.loads(line)
            if packet=={'op':'shutdown'}:break
            if type(packet) is not dict or set(packet)!={'op','text'} or packet['op']!='speak' or not valid_text(packet['text']) or '\n' in packet['text'] or '\r' in packet['text']:
                raise ValueError('invalid_packet')
            started=time.monotonic();child.stdin.write(packet['text']+'\n');child.stdin.flush()
            chunks=0
            deadline=time.monotonic()+60
            while True:
                result=responses.receive(max(0.,deadline-time.monotonic()))
                if len(result)==3 and result[0]=='DONE':
                    if int(result[2])!=chunks or chunks<1:raise RuntimeError('matcha_chunk_count')
                    print(json.dumps({'event':'tts_done','chunks':chunks,'synthesis_s':round(time.monotonic()-started,3),'model_s':float(result[1])}),flush=True)
                    break
                if len(result)!=4 or result[0]!='CHUNK' or int(result[1])!=chunks+1:
                    raise RuntimeError('matcha_synthesis_failed')
                raw=(ROOT/result[3]).resolve()
                if raw.parent!=(ROOT/'runs').resolve() or raw.suffix!='.wav':raise ValueError('invalid_output_path')
                try:path=normalize(raw)
                finally:raw.unlink(missing_ok=True)
                chunks+=1
                print(json.dumps({'event':'tts_chunk','index':chunks,'path':path,'model_s':float(result[2])},ensure_ascii=False),flush=True)
    finally:
        if child.poll() is None:
            child.terminate()
            try:child.wait(timeout=3)
            except subprocess.TimeoutExpired:child.kill();child.wait(timeout=2)
        child.stdin.close();child.stdout.close()
    return 0

if __name__=='__main__':
    try:raise SystemExit(main())
    except KeyboardInterrupt:raise SystemExit(130)
