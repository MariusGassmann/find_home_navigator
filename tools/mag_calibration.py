"""Offline QMC5883P ellipsoid calibration with independent validation.

Model: corrected = matrix @ (raw - offset), in sensor axes.
Physical model: NXP AN5019 section 6 (hard iron + symmetric soft iron).
Our implementation uses normalized linear least squares, not NXP's source code.
Free rotations cannot determine absolute field strength or mounting rotation.
"""
import argparse
import hashlib
import json
import math
import numpy as np
from pathlib import Path
from sensor_analysis import read_capture


def correct(values,c):
    return [tuple(sum(row[j]*(v[j]-c['offset_uT'][j]) for j in range(3))
                  for row in c['matrix']) for v in values]


def load(path):
    c=json.loads(Path(path).read_text())
    if (c['schema'],c['sensor'],c['frame'],c['range_gauss'],c['counts_per_uT'])!=(1,'QMC5883P','sensor_xyz',8,37.5):
        raise ValueError('Expected sensor-frame QMC5883P +/-8 G calibration')
    values=[*c['offset_uT'],*(v for row in c['matrix'] for v in row),c['field_uT']]
    if len(c['offset_uT'])!=3 or len(c['matrix'])!=3 or any(len(r)!=3 for r in c['matrix']):
        raise ValueError('Expected three axes')
    if not all(math.isfinite(v) for v in values) or not 15<=c['field_uT']<=100:
        raise ValueError('Invalid calibration values')
    return c


def fit(values):
    v = np.asarray(values,dtype=float)
    if v.ndim!=2 or v.shape[1]!=3 or len(v)<300 or not np.isfinite(v).all():
        raise ValueError('Need at least 300 finite XYZ samples')
    origin = v.mean(axis=0)
    scale = float(np.sqrt(np.mean(np.sum((v-origin)**2, axis=1))))
    if scale < 1:
        raise ValueError('Insufficient field variation; rotate around all three axes')
    x, y, z = ((v-origin)/scale).T
    design = np.column_stack((x*x, y*y, z*z, 2*x*y, 2*x*z, 2*y*z, x, y, z))
    c, _, rank, singular = np.linalg.lstsq(design, np.ones(len(v)), rcond=None)
    if rank < 9 or singular[0]/singular[-1] > 1000:
        raise ValueError('Insufficient independent orientations; rotate all three axes')
    q = np.array([[c[0], c[3], c[4]], [c[3], c[1], c[5]], [c[4], c[5], c[2]]])
    if np.linalg.eigvalsh(q).min() <= 0:
        raise ValueError('Data does not describe a physical ellipsoid')
    centre = -.5*np.linalg.solve(q, c[6:])
    eigen, basis = np.linalg.eigh(q/(1 + centre @ q @ centre))
    root = np.sqrt(eigen)
    common = np.prod(root)**(1/3)
    gains = root/common
    if gains.min() < .25 or gains.max() > 4:
        raise ValueError('Implausible distortion; inspect mounting and magnetic interference')
    cal = dict(schema=1, sensor='QMC5883P', frame='sensor_xyz', range_gauss=8,
               counts_per_uT=37.5, offset_uT=(origin+scale*centre).tolist(),
               matrix=((basis*gains) @ basis.T).tolist(), field_uT=float(scale/common))
    if not 15 <= cal['field_uT'] <= 100:
        raise ValueError(f"Implausible fitted field scale: {cal['field_uT']:.1f} uT (expected 15-100)")
    return cal


def metrics(values,c):
    corrected=correct(values,c)
    if any(math.hypot(*v)<1e-6 for v in corrected): raise ValueError('Zero corrected field; repeat away from interference')
    errors=sorted(abs(math.hypot(*v)/c['field_uT']-1) for v in corrected)
    directions=[tuple(x/math.hypot(*v) for x in v) for v in corrected]
    spread=np.linalg.eigvalsh(np.asarray(directions).T @ np.asarray(directions)/len(directions))
    coverage=spread[0]>=.08 and all(min(v[i] for v in directions)<-.65 and max(v[i] for v in directions)>.65 for i in range(3))
    rms=math.sqrt(sum(e*e for e in errors)/len(errors)); p95=errors[int(.95*(len(errors)-1))]
    return dict(samples=len(values),coverage=bool(coverage),rms_fraction=rms,p95_fraction=p95,max_fraction=max(errors),
                accepted=bool(coverage and rms<=.05 and p95<=.10 and max(errors)<=.20))


def capture(path):
    segments=read_capture(path)
    if not segments: raise ValueError('No sensor data')
    rows=segments[-1].magnetic
    if any(r[5]&2 for r in rows): raise ValueError('Compass overflow')
    rows=[r for r in rows if r[5]&1]
    if len(rows)<300 or rows[-1][0]-rows[0][0]<20000: raise ValueError('Rotate for at least 20 seconds')
    return [tuple(r[i]/37.5 for i in (2,3,4)) for r in rows]


def plot(training, validation, cal, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 3, figsize=(11,7), layout='constrained')
    for row in range(2):
        for ax, (i,j) in zip(axes[row], ((0,1),(0,2),(1,2))):
            for values, label in ((training,'fit'), (validation,'validation')):
                v = np.asarray(values if row == 0 else correct(values, cal))
                ax.scatter(v[:,i], v[:,j], s=2, alpha=.4, label=label)
            ax.set(xlabel='XYZ'[i]+' [uT]', ylabel='XYZ'[j]+' [uT]', aspect='equal',
                   title='Raw' if row == 0 else 'Corrected')
            ax.grid(alpha=.3)
    axes[0,0].legend()
    fig.savefig(path, dpi=140)
    plt.close(fig)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('capture',type=Path)
    p.add_argument('--validation',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--report',type=Path,required=True,help='New directory for report and comparison plot')
    args=p.parse_args()
    if args.output.exists() or args.report.exists(): p.error('Use new output/report paths; preserve previous results')
    if len({args.capture.resolve(),args.validation.resolve(),args.output.resolve()})!=3:
        p.error('Use distinct inputs and output')
    report=dict(accepted=False)
    try:
        train,check=capture(args.capture),capture(args.validation)
        if train==check: raise ValueError('Validation must be a separate rotation recording')
        c=fit(train)
        report.update(training=metrics(train,c),validation=metrics(check,c),candidate=c)
        report['accepted']=all(report[k]['accepted'] for k in ('training','validation'))
        if not report['accepted']: report['error']='Coverage/field checks failed; calibration not published'
        args.report.mkdir(parents=True)
        plot(train,check,c,args.report/'comparison.png')
        if report['accepted']:
            c['quality']={k:report[k] for k in ('training','validation','accepted')}
            c['method']='symmetric ellipsoid; determinant-one scale'
            c['source']={str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in (args.capture,args.validation)}
            args.output.parent.mkdir(parents=True,exist_ok=True)
            with args.output.open('x') as output: json.dump(c,output,indent=2,allow_nan=False)
            print('Saved',args.output)
    except (ValueError,OSError,np.linalg.LinAlgError) as error:
        report['error']=str(error)
    args.report.mkdir(parents=True,exist_ok=True)
    (args.report/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(report,indent=2))
    raise SystemExit(0 if report['accepted'] else 1)
