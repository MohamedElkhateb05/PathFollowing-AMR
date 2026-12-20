"""Render a camera replay and estimation plots from the two recorded wide runs."""
import csv
import json
from pathlib import Path

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse
import numpy as np

root = Path(__file__).resolve().parents[1] / 'evidence/estimation'
video = cv2.VideoWriter(str(root / 'discussion.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), 20, (1280, 720))
assert video.isOpened()
fig, axes = plt.subplots(2, 2, figsize=(14, 7), layout='constrained')
for task in (1, 2):
    folder = root / f'demo{task}'
    scene = json.loads((folder / 'scene.json').read_text())
    with (folder / 'trace.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    def values(key):
        return np.array([float(row[key]) for row in rows])
    t, x, y, yaw = map(values, ('t', 'x', 'y', 'yaw'))
    origin = scene['start']
    valid = np.array([row['state'] in ('LANE_FOLLOW','LANE_CHANGE','LANE_ACQUIRE') for row in rows])
    ax, ellipse = axes[task-1]
    # Compare at the estimate's own header time when the run logged it; older runs pair by receive time.
    stamped = 'est_stamp' in rows[0] and np.isfinite(np.array([float(r['est_stamp'] or 'nan') for r in rows])).any()
    if stamped:
        te = np.array([float(r['est_stamp'] or 'nan') for r in rows])
        y_ref = np.interp(te, values('truth_stamp'), y, left=np.nan, right=np.nan)
    else:
        y_ref = y
    for key, name in [('py','Prior'), ('ey','Corrected')]:
        err = (values(key) + origin['y'] - y_ref)*1000
        ax.plot(t[valid], err[valid], label=name, linewidth=1)
    sigma = 2000*np.sqrt(values('pyy'))
    ax.fill_between(t[valid], -sigma[valid], sigma[valid], alpha=.12, label='Model +/- 2 SD')
    ax.set(title=f'Task {task}   /   Lateral error against Gazebo truth ' + ('(header-time aligned)' if stamped else '(receive-time pairing)'), xlabel='Simulation time (s)', ylabel='Error (mm)')
    ax.legend(loc='best', ncol=3, fontsize=8)
    for i in np.flatnonzero(valid)[::60]:
        xx, xy, yy = [float(rows[i][k]) for k in ('pxx','pxy','pyy')]
        eig, vec = np.linalg.eigh([[xx,xy],[xy,yy]])
        angle = np.degrees(np.arctan2(*vec[::-1,1]))
        ellipse.add_patch(Ellipse((float(rows[i]['ex']),float(rows[i]['ey'])), * (4*np.sqrt(eig[::-1])), angle=angle, color='#cc5500', alpha=.65))
    ellipse.plot(values('ex')[valid], values('ey')[valid], lw=1)
    ellipse.set(title='Road-frame estimate and 2 SD ellipses (vertical scale expanded)', xlabel='Forward (m)', ylabel='Lateral (m)')
    cap = cv2.VideoCapture(str(folder/'camera.mp4'))
    count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    saved = set()
    for j in range(count):
        ok, camera = cap.read()
        assert ok
        i = round(j*(len(rows)-1)/max(count-1,1))
        row = rows[i]
        frame = np.full((720,1280,3), (37,28,20), np.uint8)
        def label(text, point, size=.7, color=(238,241,244)):
            cv2.putText(frame, text, point, 0, size, color, 1, cv2.LINE_AA)
        title = 'Visual lane acquisition' if task==1 else 'Obstacle avoidance'
        label(f'MCT443s    /    Task {task}    /    {title}', (42,55), 1.0)
        frame[102:582,42:682] = cv2.resize(camera[:240],(640,480))
        label('ROS camera   /   perception overlay', (42,620))
        label('GAZEBO    /    0.60 m lanes', (734,124))
        label(row['state'], (734,193), .92, (115,225,155))
        label(f'Simulation time     {t[i]:.2f} s', (734,250))
        label(f'Heading              {np.degrees(yaw[i]):.1f} deg', (734,300))
        label(f'Speed                {float(row["v"]):.2f} m/s', (734,350))
        for n, key in enumerate(('left','right')):
            distance = float(row['r_'+key])
            value = f'{distance:.2f} m' if np.isfinite(distance) else 'no echo'
            label(f'Sonar {key:<6}         {value}', (734,410+n*48))
        label('Driven path   /   top view', (734,525))
        def point(a,b):
            return round(760+44*a), round(602-80*b)
        for tape in scene['tapes']:
            cv2.line(frame,point(0,tape['y']),point(10,tape['y']),(160,160,160),2)
        for ob in scene['obstacles']:
            cv2.circle(frame,point(ob['x'],ob['y']),9,(50,120,255),-1)
        cv2.polylines(frame,[np.array([point(a,b) for a,b in zip(x[:i+1:3],y[:i+1:3])],np.int32)],False,(115,225,155),2)
        cv2.arrowedLine(frame,point(x[i],y[i]),point(x[i]+.45*np.cos(yaw[i]),y[i]+.25*np.sin(yaw[i])),(255,255,255),3,tipLength=.45)
        label('Recorded camera and telemetry replay   /   approximate frame alignment', (42,689),.53)
        video.write(frame)
        if row['state'] not in saved and row['state'] in ('SEARCH','LANE_CHANGE','LANE_FOLLOW','FINISHED') and (row['state']!='LANE_CHANGE' or y[i]>-.08):
            cv2.imwrite(str(folder/(row['state']+'.png')),frame)
            saved.add(row['state'])
    cap.release()
video.release()
fig.savefig(root/'filter.png',dpi=150)
