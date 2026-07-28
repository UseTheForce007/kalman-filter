#!/usr/bin/env python3
import math, bisect, os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def wrap(a): return math.atan2(math.sin(a), math.cos(a))

# Paths
base = 'data/MRCLAM_Dataset9'
ekf_file = 'ekf_output.csv'
lm_file = os.path.join(base, 'Landmark_Groundtruth.dat')
bc_file = os.path.join(base, 'Barcodes.dat')
meas_file = os.path.join(base, 'Robot1_Measurement.dat')
odom_file = os.path.join(base, 'Robot1_Odometry.dat')
gt_file = os.path.join(base, 'Robot1_Groundtruth.dat')

# load landmarks (subject -> (x,y))
landmarks = {}
with open(lm_file) as f:
    for line in f:
        line=line.strip()
        if not line or line.startswith('#'): continue
        p=line.split()
        landmarks[int(p[0])] = (float(p[1]), float(p[2]))

# barcode -> subject
barcode_to_subject = {}
with open(bc_file) as f:
    for line in f:
        line=line.strip()
        if not line or line.startswith('#'): continue
        p=line.split()
        subject = int(p[0]); barcode = int(p[1])
        barcode_to_subject[barcode] = subject

# events (odom then meas) — stable sort by time
events=[]
with open(odom_file) as f:
    for line in f:
        line=line.strip()
        if not line or line.startswith('#'): continue
        t,v,w = map(float, line.split())
        events.append(('odom', t, v, w))
with open(meas_file) as f:
    for line in f:
        line=line.strip()
        if not line or line.startswith('#'): continue
        t,subj_barcode,r,b = line.split()
        events.append(('meas', float(t), int(subj_barcode), float(r), float(b)))
# stable sort keeping original order for same timestamps
events = sorted(list(enumerate(events)), key=lambda x: (x[1][1], x[0]))
events = [e for idx,e in events]

# load ekf outputs
ekf=[]
with open(ekf_file) as f:
    header=f.readline()
    for line in f:
        parts=line.strip().split(',')
        if len(parts) < 5: continue
        t=float(parts[0]); typ=parts[1]; x=float(parts[2]); y=float(parts[3]); th=float(parts[4])
        ekf.append((t,typ,x,y,th))

N = min(len(events), len(ekf))
res_range=[]; res_bearing=[]; outliers=[]
for i in range(N):
    ev = events[i]; ek = ekf[i-1] if i>0 else ekf[i]
    if ev[0] != 'meas': continue
    _, t_m, barcode, r_meas, b_meas = ev
    subj = barcode_to_subject.get(barcode)
    if subj is None: continue
    lm = landmarks.get(subj)
    if lm is None: continue
    t_prior,_, x_prior,y_prior,th_prior = ek
    lx,ly = lm
    pred_r = math.hypot(lx - x_prior, ly - y_prior)
    pred_b = wrap(math.atan2(ly - y_prior, lx - x_prior) - th_prior)
    dr = r_meas - pred_r
    db = wrap(b_meas - pred_b)
    res_range.append(dr); res_bearing.append(db)
    if abs(dr) > 0.5 or abs(db) > 0.5:
        outliers.append((i, t_m, barcode, subj, dr, db))

# Stats
import statistics
print('measurements used:', len(res_range))
print('range mean,std,max:', statistics.mean(res_range) if res_range else 0, statistics.pstdev(res_range) if res_range else 0, max(abs(x) for x in res_range) if res_range else 0)
print('bearing mean,std,max:', statistics.mean(res_bearing) if res_bearing else 0, statistics.pstdev(res_bearing) if res_bearing else 0, max(abs(x) for x in res_bearing) if res_bearing else 0)
print('outliers:', len(outliers))
for o in outliers[:10]:
    print('outlier:', o)

# Plots
plt.figure(figsize=(8,4))
plt.hist(res_range, bins=80)
plt.title('Range residuals (meas - pred)')
plt.xlabel('meters')
plt.tight_layout(); plt.savefig('res_range_hist.png')

plt.figure(figsize=(8,4))
plt.hist(res_bearing, bins=80)
plt.title('Bearing residuals (meas - pred)')
plt.xlabel('radians')
plt.tight_layout(); plt.savefig('res_bearing_hist.png')

# first 200 residuals time series
plt.figure(figsize=(10,4))
plt.plot(res_range[:200], label='range res (m)')
plt.plot([x*0.2 for x in res_bearing[:200]], label='bearing res *0.2 (rad scaled)')
plt.legend(); plt.tight_layout(); plt.savefig('residuals_ts.png')

# trajectory overlay: plot groundtruth as continuous curve and EKF estimate on top
gt_times=[]; gt_x=[]; gt_y=[]
with open(gt_file) as f:
    for line in f:
        line=line.strip()
        if not line or line.startswith('#'): continue
        p=line.split(); gt_times.append(float(p[0])); gt_x.append(float(p[1])); gt_y.append(float(p[2]))

# ekf trajectory
ekf_x = [e[2] for e in ekf]; ekf_y = [e[3] for e in ekf]

# Optionally downsample groundtruth for plotting to reduce file size (plot every 10th sample)
downsample = max(1, len(gt_x)//2000)
gt_x_plot = gt_x[::downsample]
gt_y_plot = gt_y[::downsample]

plt.figure(figsize=(6,6))
plt.plot(gt_x_plot, gt_y_plot, 'g-', linewidth=1, label='groundtruth (full)')
plt.plot(ekf_x, ekf_y, 'r-', linewidth=1, label='EKF estimate')
# landmarks
lx = [v[0] for v in landmarks.values()]; ly=[v[1] for v in landmarks.values()]
plt.scatter(lx, ly, c='k', marker='x', label='landmarks')
plt.legend(); plt.axis('equal'); plt.title('Trajectory overlay')
plt.xlabel('x [m]'); plt.ylabel('y [m]')
plt.tight_layout(); plt.savefig('traj_overlay.png')

print('Wrote: res_range_hist.png, res_bearing_hist.png, residuals_ts.png, traj_overlay.png')
