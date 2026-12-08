"""Summarize automatic live PROFILE records; no energy model or sensor replay."""
import argparse
import json
from pathlib import Path


def analyse(path):
    result=None
    for line in Path(path).read_text(errors='replace').splitlines():
        if line.startswith('# SENSOR '): result=None
        if not line.startswith('PROFILE,'): continue
        _,algorithm,*fields=line.split(',')
        values={k:int(v) for k,v in (f.split('=',1) for f in fields)}
        hz,elapsed=values['hz'],values['elapsed_ms']
        if algorithm not in ('A','B') or hz<=0 or elapsed<10000:
            raise ValueError('Invalid live profile')
        result=dict(capture=str(path),algorithm=algorithm,cpu_hz=hz,elapsed_ms=elapsed)
        for sensor in ('imu','mag'):
            calls,cycles=values[sensor+'_calls'],values[sensor+'_cycles']
            if calls<0 or cycles<0 or (not calls and cycles): raise ValueError('Invalid counters')
            result[sensor]=dict(calls=calls,total_cycles=cycles,
                mean_cycles=cycles/calls if calls else None,processing_ms=cycles/hz*1000)
        result['total_processing_ms']=sum(result[s]['processing_ms'] for s in ('imu','mag'))
    if result is None: raise ValueError('No completed live PROFILE record in the last boot')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('captures',type=Path,nargs='+')
    args=p.parse_args()
    try: print(json.dumps([analyse(path) for path in args.captures],indent=2))
    except (ValueError,KeyError,OSError) as error: p.exit(1,str(error)+'\n')
