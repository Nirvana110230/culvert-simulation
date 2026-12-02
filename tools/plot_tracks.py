"""Overlay estimated P1 pose and independent Gazebo truth with initial SE(3) alignment."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def rotation(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def read(path):
    with path.open() as stream:
        return np.array([[float(row[k]) for k in ('t','x','y','z','qx','qy','qz','qw')]
                         for row in csv.DictReader(stream)])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    parser.add_argument('record', type=Path)
    args = parser.parse_args()
    truth = read(args.record/'truth.csv')
    estimate = read(args.record/'p1.csv')
    if len(truth) < 2 or len(estimate) < 2:
        raise SystemExit('need at least two truth and P1 trajectories')
    manifest = json.loads((args.run/'resolved.json').read_text())
    # Native P1 output is the IMU/body state. Bring truth from base to the IMU origin.
    offset = np.array(manifest['frames']['sim_imu'][:3])
    imu_rpy = manifest['frames']['sim_imu'][3:]
    rx, ry, rz = (np.array([[1,0,0],[0,np.cos(imu_rpy[0]),-np.sin(imu_rpy[0])],
                            [0,np.sin(imu_rpy[0]),np.cos(imu_rpy[0])]]),
                  np.array([[np.cos(imu_rpy[1]),0,np.sin(imu_rpy[1])],[0,1,0],
                            [-np.sin(imu_rpy[1]),0,np.cos(imu_rpy[1])]]),
                  np.array([[np.cos(imu_rpy[2]),-np.sin(imu_rpy[2]),0],
                            [np.sin(imu_rpy[2]),np.cos(imu_rpy[2]),0],[0,0,1]]))
    native_truth = np.array([row[1:4]+rotation(row[4:8])@offset for row in truth])
    estimate = estimate[(estimate[:,0]>=truth[0,0]) & (estimate[:,0]<=truth[-1,0])]
    if len(estimate) < 2:
        raise SystemExit('trajectory time spans do not overlap')
    matched = np.column_stack([np.interp(estimate[:,0], truth[:,0], native_truth[:,i])
                               for i in range(3)])
    j = int(np.argmin(np.abs(truth[:,0]-estimate[0,0])))
    r = rotation(truth[j,4:8]) @ rz @ ry @ rx @ rotation(estimate[0,4:8]).T
    aligned = (estimate[:,1:4]-estimate[0,1:4])@r.T + matched[0]
    error = np.linalg.norm(aligned-matched, axis=1)
    fig, axs = plt.subplots(1, 2, figsize=(10, 4), layout='constrained')
    axs[0].plot(native_truth[:,0], native_truth[:,1], label='Gazebo truth at IMU origin')
    axs[0].plot(aligned[:,0], aligned[:,1], label='P1 initial SE(3) alignment')
    axs[0].axis('equal')
    axs[0].set(xlabel='World X (m)', ylabel='World Y (m)')
    axs[0].legend(fontsize=8)
    axs[1].plot(estimate[:,0], error)
    axs[1].set(xlabel='Simulation time (s)', ylabel='Position error (m)')
    for ax in axs:
        ax.grid(alpha=.3)
    fig.savefig(args.record/'truth_p1.png', dpi=160)
    result = dict(samples=len(error), initial_alignment_only=True, rmse_m=float(np.sqrt(np.mean(error**2))),
                  median_m=float(np.median(error)), max_m=float(np.max(error)))
    (args.record/'alignment.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
