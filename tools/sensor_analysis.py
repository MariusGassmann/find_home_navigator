"""Plot decoded STM32 GNSS telemetry and raw compass samples; last boot by default."""
import argparse
from dataclasses import dataclass, field
import json
from pathlib import Path
from statistics import median


@dataclass
class Segment:
    positions: list = field(default_factory=list)
    magnetic: list = field(default_factory=list)
    status: list = field(default_factory=list)


def read_capture(path):
    segments=[Segment()]
    for line in Path(path).read_text(errors='replace').splitlines():
        s=segments[-1]
        if line.startswith('# SENSOR '):
            if s.positions or s.magnetic or s.status: segments.append(Segment())
            continue
        try:
            p=line.split(',')
            if p[0]=='MAG' and len(p)==7:
                sample=tuple(map(int,p[1:]))
                # A reset banner can be truncated while UART is already streaming.
                if s.magnetic and sample[0]<s.magnetic[-1][0]:
                    s=Segment(); segments.append(s)
                s.magnetic.append(sample)
            elif p[0]=='GNSS':
                tick=int(p[1]); values=dict(item.split('=',1) for item in p[3:])
                values={k:int(v) for k,v in values.items()}
                s.status.append((tick,p[2],values))
                if p[2]=='FIX':
                    s.positions.append((tick,values['lat_e7']/1e7,values['lon_e7']/1e7,
                                        values['sat'],values['hdop_x100']/100))
        except (ValueError,KeyError):
            continue
    return [s for s in segments if s.positions or s.magnetic or s.status]


def plots(s,output):
    import matplotlib.pyplot as plt
    from gps_map import GPSMap
    if s.positions:
        origin=tuple(median(p[i] for p in s.positions) for i in (1,2))
        points=[GPSMap.local(p[1:3],origin) for p in s.positions]
        fig,ax=plt.subplots()
        ax.plot(*zip(*points),'.-',markersize=3)
        ax.set(xlabel='East of median [m]',ylabel='North of median [m]',
               title='GNSS spread (includes movement)',aspect='equal')
        ax.grid(); fig.savefig(output/'gnss.png'); plt.close(fig)
    if s.magnetic:
        fig,axes=plt.subplots(1,3,figsize=(10,3))
        for ax,(i,j) in zip(axes,((2,3),(2,4),(3,4))):
            ax.plot([r[i]/37.5 for r in s.magnetic],[r[j]/37.5 for r in s.magnetic],'.',markersize=2)
            ax.set(xlabel='XYZ'[i-2]+' [uT]',ylabel='XYZ'[j-2]+' [uT]',aspect='equal'); ax.grid()
        fig.tight_layout(); fig.savefig(output/'magnetic.png'); plt.close(fig)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('capture',type=Path)
    p.add_argument('--output',type=Path,default=Path('captures/analysis'))
    args=p.parse_args()
    segments=read_capture(args.capture)
    if not segments: p.error('No decoded GNSS or MAG records')
    s=segments[-1]; args.output.mkdir(parents=True,exist_ok=True)
    report=dict(position_samples=len(s.positions),magnetic_samples=len(s.magnetic),
                last_gnss=s.status[-1] if s.status else None)
    (args.output/'summary.json').write_text(json.dumps(report,indent=2))
    plots(s,args.output); print(json.dumps(report,indent=2))
