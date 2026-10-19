#!/usr/bin/env python3
"""Estimate the arm's max payload over the poses of a logged PBVSRobogamiController run

For every analyzed log sample, each robogami module is rebuilt from its URDF at its logged floating
base pose and joint configuration. For module k, everything above it (higher modules + the payload
at the cup) moves rigidly with k's "top" link, so each motor's static holding torque follows by
virtual work through k's loop closures (leg2/leg3 welded to the top hexagon, as the controller's
position contacts do). Torques are linear in the payload, tau = tau0 + P * tau1, so the max payload
keeping every motor under its limit is closed-form per sample.

Statics only: no dynamics, no structural strength, torque limits = fraction of each URDF's effort
(datasheet stall torque).

Usage:
    python3 estimate_payload.py <log.bin>
    python3 estimate_payload.py <log.bin> --step 0.05 --limits 1.0 0.5 0.3
"""
import argparse
import math
import xml.etree.ElementTree as ET

import mc_log_ui
import mc_rbdyn
import numpy as np
from ament_index_python.packages import get_package_share_directory

G = 9.81
MOTORS = ['l1', 'l2', 'l3']
CLOSURES = (('leg2TopPlate', 'leg2TopMove'), ('leg3TopPlate', 'leg3TopMove'))


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]])


def axis_R(a, t):
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t)*K + (1 - math.cos(t))*K@K


def homogeneous(R, p):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p
    return T


def vec(s):
    return np.array([float(v) for v in (s or '0 0 0').split()])


class Module:
    """One robogami module: URDF kinematics/inertials and its logged state."""
    def __init__(self, log, name, variant, urdf_dir):
        self.log, self.name = log, name
        root = ET.parse(f'{urdf_dir}/{variant}.urdf').getroot()
        self.children, self.dof, self.effort = {}, [], {}
        for j in root.findall('joint'):
            o = j.find('origin'); ax = j.find('axis')
            d = dict(name=j.get('name'), type=j.get('type'), child=j.find('child').get('link'),
                     T=homogeneous(rpy_to_R(*vec(o.get('rpy') if o is not None else None)),
                                   vec(o.get('xyz') if o is not None else None)),
                     axis=vec(ax.get('xyz')) if ax is not None else None)
            self.children.setdefault(j.find('parent').get('link'), []).append(d)
            if d['type'] == 'revolute':
                self.dof.append(d['name'])
            if d['name'] in MOTORS:
                self.effort[d['name']] = float(j.find('limit').get('effort'))
        self.inertial = {}
        for l in root.findall('link'):
            i = l.find('inertial')
            if i is not None:
                o = i.find('origin')
                self.inertial[l.get('name')] = (float(i.find('mass').get('value')), vec(o.get('xyz') if o is not None else None))
        self.ref = list(mc_rbdyn.get_robot_module(variant).ref_joint_order())

    def fk(self, q, T0=np.eye(4)):
        X, stack = {'base': T0}, ['base']
        while stack:
            p = stack.pop()
            for j in self.children.get(p, []):
                T = X[p] @ j['T']
                if j['type'] == 'revolute':
                    T = T @ homogeneous(axis_R(j['axis'], q.get(j['name'], 0.0)), np.zeros(3))
                X[j['child']] = T
                stack.append(j['child'])
        return X

    def mass_points(self, X):
        return [(m, (X[l] @ np.append(c, 1))[:3]) for l, (m, c) in self.inertial.items() if l in X]

    def closure(self, q, rel0):
        X, e = self.fk(q), []
        for a, b in CLOSURES:
            rel = np.linalg.inv(X[a]) @ X[b]
            dR = rel[:3, :3] @ rel0[a][:3, :3].T
            e += list(rel[:3, 3] - rel0[a][:3, 3]) + [(dR[2, 1] - dR[1, 2]) / 2, (dR[0, 2] - dR[2, 0]) / 2, (dR[1, 0] - dR[0, 1]) / 2]
        return np.array(e)

    def q(self, i):
        return {n: self.log[f'{self.name}_qOut_{k}'][i] for k, n in enumerate(self.ref)}

    def base_pose(self, i):
        """World pose of the module's floating base (logged rotation is sva's E = R^T)."""
        w, x, y, z = (self.log[f'{self.name}_ff_q{c}'][i] for c in 'wxyz')
        E = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                      [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                      [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
        return homogeneous(E.T, [self.log[f'{self.name}_ff_t{c}'][i] for c in 'xyz'])

    def holding_torques(self, q, T0, above_top, payload_top):
        """Motor torques without payload (tau0) and per kg of payload (tau1). above_top: [(mass,
        point in this module's 'top' frame)] of everything above; payload_top: payload point, same frame."""
        def pe(qq):
            X = self.fk(qq, T0)
            own = sum(m * G * p[2] for m, p in self.mass_points(X))
            up = sum(m * G * (X['top'] @ np.append(p, 1))[2] for m, p in above_top)
            return np.array([own + up, G * (X['top'] @ np.append(payload_top, 1))[2]])

        X0 = self.fk(q)
        rel0 = {a: np.linalg.inv(X0[a]) @ X0[b] for a, b in CLOSURES}
        h = 1e-6

        def dq(n, s):
            qq = dict(q); qq[n] = qq.get(n, 0.0) + s
            return qq
        Jc = np.array([(self.closure(dq(n, h), rel0) - self.closure(dq(n, -h), rel0)) / (2*h) for n in self.dof]).T
        g = np.array([(pe(dq(n, h)) - pe(dq(n, -h))) / (2*h) for n in self.dof])
        im = [self.dof.index(n) for n in MOTORS]
        ip = [k for k in range(len(self.dof)) if k not in im]
        A = -np.linalg.pinv(Jc[:, ip]) @ Jc[:, im]  # passive joint velocities per motor velocity
        tau = g[im] + A.T @ g[ip]
        return tau[:, 0], tau[:, 1]


def max_payload(tau0, tau1, limit):
    """Largest P with |tau0 + P tau1| <= limit for every motor, and the (module, motor) that sets it."""
    with np.errstate(divide='ignore', invalid='ignore'):
        b = np.where(tau1 > 1e-9, (limit - tau0) / tau1, np.where(tau1 < -1e-9, (limit + tau0) / -tau1, np.inf))
    k = np.unravel_index(np.argmin(b), b.shape)
    return b[k], k


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('log', help='mc_rtc .bin log of a PBVSRobogamiController run')
    parser.add_argument('--step', type=float, default=0.1, help='time between analyzed samples [s]')
    parser.add_argument('--limits', type=float, nargs='+', default=[1.0, 0.5],
                        help='torque limits to report, as fractions of stall torque')
    parser.add_argument('--modules', nargs='+',
                        default=['robogami_big', 'robogami_medium', 'robogami_small'],
                        help='module variants, base to tip (must match the controller)')
    parser.add_argument('--cup-offset', type=float, nargs=3, default=[0.05, 0.0, 0.0],
                        help="payload point in the endEffector frame (cup's origin in the controller config)")
    parser.add_argument('--robot-module-path', nargs='*', default=[],
                        help='extra mc_robogami module paths, e.g. its build/src folder')
    args = parser.parse_args()

    if args.robot_module_path:
        mc_rbdyn.RobotLoader.update_robot_module_path(args.robot_module_path)
    urdf_dir = get_package_share_directory('robogami_description') + '/urdf'
    log = mc_log_ui.read_log(args.log)
    t = np.array(log['t'])
    states = log['Executor_Main']
    mods = [Module(log, f'robogami_{i}', v, urdf_dir) for i, v in enumerate(args.modules, start=1)]
    stall = np.array([[m.effort[n] for n in MOTORS] for m in mods])
    short = [v.split('_')[1] for v in args.modules]

    samples = []
    for i in np.searchsorted(t, np.arange(t[0], t[-1], args.step)):
        qs = [m.q(i) for m in mods]
        T0s = [m.base_pose(i) for m in mods]
        Xs = [m.fk(q, T0) for m, q, T0 in zip(mods, qs, T0s)]
        payload = (Xs[-1]['endEffector'] @ np.append(args.cup_offset, 1))[:3]
        tau0, tau1 = [], []
        for k, m in enumerate(mods):
            to_top = lambda p, inv=np.linalg.inv(Xs[k]['top']): (inv @ np.append(p, 1))[:3]
            above = [(mass, to_top(p)) for j in range(k + 1, len(mods)) for mass, p in mods[j].mass_points(Xs[j])]
            a, b = m.holding_torques(qs[k], T0s[k], above, to_top(payload))
            tau0.append(a); tau1.append(b)
        samples.append(dict(t=t[i] - t[0], state=states[i], tau0=np.array(tau0), tau1=np.array(tau1),
                            reach=np.linalg.norm(payload - T0s[0][:3, 3])))
    print(f'{len(samples)} samples from {args.log}')

    for frac in args.limits:
        print(f'\n=== torque limit: {frac*100:g}% of stall ===')
        for state in dict.fromkeys(s['state'] for s in samples):
            sel = [s for s in samples if s['state'] == state]
            res = [max_payload(s['tau0'], s['tau1'], frac * stall) for s in sel]
            P = np.array([p for p, _ in res])
            who = [f'{short[k[0]]} {MOTORS[k[1]]}' for _, k in res]
            worst = int(np.argmin(P))
            print(f'{state}: {len(P)} samples, max payload worst {P.min():.2f} kg (t={sel[worst]["t"]:.1f}s, {who[worst]}), '
                  f'5th pct {np.percentile(P, 5):.2f}, median {np.median(P):.2f}, best {P.max():.2f} kg')
            print(f'    limiting motor: ' + ', '.join(f'{w} {who.count(w)}x' for w in sorted(set(who))))

    tau0 = np.array([s['tau0'] for s in samples]); tau1 = np.array([s['tau1'] for s in samples])
    print('\nno-payload torque, max (% of stall): ' + ', '.join(f'{short[m]} {100*np.abs(tau0[:, m] / stall[m]).max():.0f}%' for m in range(len(mods))))
    print('torque per kg of payload, max (Nm/kg): ' + ', '.join(f'{short[m]} {np.abs(tau1[:, m]).max():.2f}' for m in range(len(mods))))
    reach = [s['reach'] for s in samples]
    print(f'payload distance from the arm base: {min(reach)*100:.1f}-{max(reach)*100:.1f} cm')


if __name__ == '__main__':
    main()
