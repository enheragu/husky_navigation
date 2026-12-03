"""Multi-session pose graph on gtsam 4.2 (Levenberg-Marquardt): one Pose3 per keyframe in the map (ENU) frame.

Factors: odometry BetweenFactors (sigma grows with distance; jumps are down-weighted), gravity attitude priors
(Pose3AttitudeFactor from the accelerometer), GNSS antenna position priors (CustomFactor with the lever arm,
robust Huber; optionally with a constant GNSS bias variable: z = antenna position + b), bias priors, loop closures
(BetweenFactors, robust Cauchy) and a weak prior per session (gauge)."""
import functools

import gtsam
import numpy as np

from map_session_logger.geometry import inv, rot_angle, skew

KEY_STRIDE = 1000000


def key(s, k):
    return int(s) * KEY_STRIDE + int(k)


def bias_key(i):
    """Key of GNSS bias variable i (a Point3 in the map frame: fix = antenna position + bias)."""
    return int(gtsam.symbol("b", int(i)))


def to_pose3(T):
    return gtsam.Pose3(gtsam.Rot3(np.asarray(T[:3, :3], dtype=float)), np.asarray(T[:3, 3], dtype=float))


def to_mat(p):
    return np.asarray(p.matrix())


def _gnss_error(lever, z, this, values, H):
    T = values.atPose3(this.keys()[0])
    R = T.rotation().matrix()
    e = R @ lever + T.translation() - z
    if H is not None:
        H[0] = np.hstack([-R @ skew(lever), R])
    return e


def _gnss_bias_error(lever, z, this, values, H):
    T = values.atPose3(this.keys()[0])
    b = values.atPoint3(this.keys()[1])
    R = T.rotation().matrix()
    e = R @ lever + T.translation() + b - z
    if H is not None:
        H[0] = np.hstack([-R @ skew(lever), R])
        H[1] = np.eye(3)
    return e


class PoseGraph(object):
    def __init__(self):
        self.graph = gtsam.NonlinearFactorGraph()
        self.values = gtsam.Values()
        self.records = []  # (kind, index in graph, info dict) for residual reports

    def _add(self, kind, factor, info):
        self.records.append((kind, self.graph.size(), info))
        self.graph.add(factor)

    def insert(self, k, T):
        if self.values.exists(k):
            self.values.update(k, to_pose3(T))
        else:
            self.values.insert(k, to_pose3(T))

    def add_odometry(self, k1, k2, T_rel, sigmas, info=None):
        n = gtsam.noiseModel.Diagonal.Sigmas(np.asarray(sigmas, float))
        self._add("odom", gtsam.BetweenFactorPose3(k1, k2, to_pose3(T_rel), n), info or {})

    def add_loop(self, k1, k2, T_rel, sigmas, robust="cauchy", c=1.0, info=None):
        info = dict(info or {})
        info.update({"k1": int(k1), "k2": int(k2), "T_rel": np.asarray(T_rel, float)})
        n = gtsam.noiseModel.Diagonal.Sigmas(np.asarray(sigmas, float))
        if robust:
            est = {"cauchy": gtsam.noiseModel.mEstimator.Cauchy, "huber": gtsam.noiseModel.mEstimator.Huber,
                   "dcs": gtsam.noiseModel.mEstimator.DCS}[robust].Create(c)
            n = gtsam.noiseModel.Robust.Create(est, n)
        self._add("loop", gtsam.BetweenFactorPose3(k1, k2, to_pose3(T_rel), n), info)

    def add_gnss(self, k, lever, z, sigmas, huber=1.345, info=None, bias=None):
        """Antenna position prior of pose k; bias: key of a GNSS bias variable (insert_bias) or None."""
        n = gtsam.noiseModel.Diagonal.Sigmas(np.asarray(sigmas, float))
        if huber:
            n = gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Huber.Create(huber), n)
        if bias is None:
            f = gtsam.CustomFactor(n, [k], functools.partial(_gnss_error, np.asarray(lever, float), np.asarray(z, float)))
        else:
            f = gtsam.CustomFactor(n, [k, int(bias)], functools.partial(_gnss_bias_error, np.asarray(lever, float),
                                                                       np.asarray(z, float)))
        self._add("gnss", f, info or {})

    def insert_bias(self, bk, b):
        b = np.asarray(b, float)
        if self.values.exists(bk):
            self.values.update(bk, b)
        else:
            self.values.insert(bk, b)

    def add_bias_prior(self, bk, mean, sigmas, info=None):
        n = gtsam.noiseModel.Diagonal.Sigmas(np.asarray(sigmas, float))
        self._add("bias_prior", gtsam.PriorFactorPoint3(bk, np.asarray(mean, float), n), info or {})

    def bias(self, bk):
        return np.asarray(self.values.atPoint3(bk), float)

    def add_attitude(self, k, up_body, sigma_rad, info=None):
        # gtsam 4.2's Pose3AttitudeFactor only takes a Diagonal model (no robust kernel)
        n = gtsam.noiseModel.Isotropic.Sigma(2, float(sigma_rad))
        u = np.asarray(up_body, float)
        f = gtsam.Pose3AttitudeFactor(k, gtsam.Unit3(np.array([0.0, 0.0, 1.0])), n, gtsam.Unit3(u / np.linalg.norm(u)))
        self._add("attitude", f, info or {})

    def add_prior(self, k, T, sigmas, info=None):
        n = gtsam.noiseModel.Diagonal.Sigmas(np.asarray(sigmas, float))
        self._add("prior", gtsam.PriorFactorPose3(k, to_pose3(T), n), info or {})

    def optimize(self, max_iter=100, verbose=False):
        p = gtsam.LevenbergMarquardtParams()
        p.setMaxIterations(int(max_iter))
        p.setRelativeErrorTol(1e-6)
        p.setAbsoluteErrorTol(1e-6)
        if verbose:
            p.setVerbosityLM("SUMMARY")
        opt = gtsam.LevenbergMarquardtOptimizer(self.graph, self.values, p)
        e0 = self.graph.error(self.values)
        res = opt.optimize()
        self.values = res
        return {"error_initial": float(e0), "error_final": float(self.graph.error(res)), "iterations": int(opt.iterations())}

    def pose(self, k):
        return to_mat(self.values.atPose3(k))

    def poses(self, keys):
        return np.stack([self.pose(k) for k in keys]) if len(keys) else np.zeros((0, 4, 4))

    def loop_residuals(self):
        """Per loop factor: (info, translation error m, rotation error deg) of the measured vs estimated relative pose."""
        out = []
        for kind, idx, info in self.records:
            if kind != "loop":
                continue
            k1, k2 = info["k1"], info["k2"]
            meas = info["T_rel"]
            est = inv(self.pose(k1)) @ self.pose(k2)
            D = inv(meas) @ est
            out.append((info, float(np.linalg.norm(D[:3, 3])), float(np.degrees(rot_angle(D[:3, :3])))))
        return out


def odometry_sigmas(dist, dang, base_t=0.02, rel_t=0.01, base_r=0.002, rel_r=0.002, rel_r_ang=0.05):
    """Diagonal sigmas (rot xyz [rad], trans xyz [m]) of a relative-pose measurement between consecutive keyframes."""
    st = base_t + rel_t * dist
    sr = base_r + rel_r * dist + rel_r_ang * dang
    return np.array([sr, sr, sr, st, st, st])
