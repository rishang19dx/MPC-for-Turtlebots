"""Tests for the extension studies: wheel-scale RLS, moving obstacles, MPCC, SQP-RTI."""
import numpy as np

from tb3_mpc.core import make_controller
from tb3_mpc.core.adaptation import WheelScaleEstimator, input_map
from tb3_mpc.core.lidar import ObstacleTracker
from tb3_mpc.core.metrics import episode_metrics
from tb3_mpc.core.model import BURGER, body_twist, rk4_step, wheel_speeds
from tb3_mpc.core.references import circle, random_spline
from tb3_mpc.core.safety_filter import CBFSafetyFilter
from tb3_mpc.core.scenarios import make_dynamic_scenario, make_scenario
from tb3_mpc.core.simulator import EpisodeConfig, PlantConfig, run_episode


# ----------------------------------------------------------------- wheel-scale RLS
def test_input_map_matches_wheel_model():
    u = np.array([0.12, 0.7])
    vr, vl = wheel_speeds(u)
    true = body_twist(1.04 * vr, 0.97 * vl)
    assert np.allclose(input_map(1.04, 0.97) @ u, true)


def test_rls_identifies_wheel_scales():
    est = WheelScaleEstimator(0.1, window=10, forgetting=0.95, p0=10.0)
    x, rng = np.zeros(3), np.random.default_rng(0)
    for k in range(300):
        u = np.array([0.15, 0.6 * np.sin(0.05 * k)])
        est.update(x)
        est.push_input(u)
        vr, vl = wheel_speeds(u)
        x = rk4_step(x, body_twist(1.05 * vr, 0.95 * vl), 0.1)
    assert np.allclose(est.theta, [1.05, 0.95], atol=0.01)


def test_adaptive_nmpc_beats_plain_under_wheel_asymmetry():
    sc = make_scenario("random_spline", 100)
    plant = PlantConfig(wheel_scale_r=1.05, wheel_scale_l=0.95)
    r = {}
    for adapt in (False, True):
        c = make_controller("nmpc", {"obstacle_mode": "none", "adapt_wheels": adapt, "adapt_window": 10,
                                     "adapt_forgetting": 0.95})
        r[adapt] = episode_metrics(run_episode(c, sc["ref"], sc["x0"], plant=plant), 5.0)["rmse_pos"]
    assert r[True] < 0.5 * r[False]


def test_default_nmpc_has_no_adaptation_and_static_packing():
    c = make_controller("nmpc", {"obstacle_mode": "cbf"})
    assert c.estimator is None
    c.observe(np.zeros(3))                      # no-op
    o3 = c._pack_obstacles(np.array([[1.0, 2.0, 0.3]]))
    o5 = c._pack_obstacles(np.array([[1.0, 2.0, 0.3, 0.1, 0.0]]))
    assert o3.shape == (3, c.cfg.max_obstacles) and np.allclose(o3, o5)


# ----------------------------------------------------------------- moving obstacles
def test_tracker_estimates_constant_velocity():
    tr = ObstacleTracker(0.1)
    for k in range(40):
        out = tr.update(np.array([[1.0 + 0.1 * 0.1 * k, -0.5, 0.15]]))
    assert out.shape == (1, 5) and np.allclose(out[0, 3:], [0.1, 0.0], atol=0.01)


def test_cbf_filter_accounts_for_obstacle_velocity():
    f = CBFSafetyFilter()
    x, u_nom = np.zeros(3), np.array([0.0, 0.0])
    # obstacle 0.4 m ahead driving at the robot: a standing robot must back off
    u, _ = f.filter(x, u_nom, np.array([[0.4, 0.0, 0.2, -0.3, 0.0]]))
    assert u[0] < 0
    u_static, _ = f.filter(x, u_nom, np.array([[0.4, 0.0, 0.2]]))
    assert np.allclose(u_static, u_nom)


def test_dynamic_scenario_is_additive_and_reproducible():
    a, b = make_dynamic_scenario(3), make_dynamic_scenario(3)
    assert np.allclose(a["obstacles"], b["obstacles"]) and a["obstacle_velocity"].shape == (2, 2)
    # the static generator is unaffected by the new function
    s1 = make_scenario("random_spline", 3, n_obstacles=2)
    make_dynamic_scenario(3)
    assert np.allclose(s1["obstacles"], make_scenario("random_spline", 3, n_obstacles=2)["obstacles"])


def test_predictive_nmpc_avoids_crossing_obstacle():
    sc = make_dynamic_scenario(101, speed=(0.10, 0.15))
    c = make_controller("nmpc", {"obstacle_mode": "cbf", "predict_obstacles": True})
    log = run_episode(c, sc["ref"], sc["x0"], obstacles=sc["obstacles"], seed=1,
                      ep=EpisodeConfig(t_extra=10.0), obstacle_velocity=sc["obstacle_velocity"])
    assert not log["collided"]


# ----------------------------------------------------------------- MPCC
def test_mpcc_follows_path():
    ref = circle(radius=0.8)
    c = make_controller("mpcc", {"obstacle_mode": "none"})
    x0 = np.array([ref.x[0] + 0.05, ref.y[0], ref.theta[0]])
    log = run_episode(c, ref, x0, ep=EpisodeConfig(t_extra=10.0))
    P = np.column_stack([ref.x, ref.y])
    d = np.min(np.hypot(log["x"][:, None, 0] - P[None, :, 0], log["x"][:, None, 1] - P[None, :, 1]), axis=1)
    assert d[log["t"] > 5].max() < 0.02
    assert np.hypot(*(log["x_final"][:2] - ref.end_pose[:2])) < 0.15


# ----------------------------------------------------------------- SQP-RTI
def test_sqp_rti_tracks_like_ipopt():
    ref = random_spline(seed=2)
    x0 = np.array([ref.x[0], ref.y[0], ref.theta[0]])
    r = {}
    for solver in ("ipopt", "sqp_rti"):
        c = make_controller("nmpc", {"obstacle_mode": "none", "solver": solver})
        log = run_episode(c, ref, x0)
        r[solver] = episode_metrics(log, 5.0)
        assert r[solver]["solver_failures"] == 0
    assert r["sqp_rti"]["rmse_pos"] < 3 * r["ipopt"]["rmse_pos"] + 1e-3
