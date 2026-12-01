# Brag plan — NMPC-CBF on a TurtleBot3 Burger

**What it is:** An NMPC controller (CasADi + IPOPT) that tracks trajectories on a TurtleBot3 Burger and dodges LiDAR-detected obstacles with CBF constraints, benchmarked against three classical controllers.
**For:** robotics/control people; classmates, recruiters, LinkedIn/X.
**Sets it apart:** same scenario, same LiDAR, same limits. The baselines with a CBF-QP safety filter never crash, but they freeze in front of the obstacle. NMPC plans around it.
**Funniest true claim:** the safety filter does its job perfectly. The robots are safe because they've stopped moving.
**Visual hook:** three baseline panels from `media/obstacle_compare.mp4` grinding to a halt at the obstacle.
**Real UI/flow shown:** `obstacle_compare.mp4` (hook), `nmpc_horizon.mp4` (reveal), real success-rate numbers from `results/tables/obstacles_summary.md`, Gazebo long-exposure trails `media/gazebo_*_figure8.png`, and the solve-time table.
**Tone:** `default` with a deadpan hook: clean, light and plot-native, in the project's own matplotlib palette.
**Share line:** "Safe? Yes. Moving? No." What classical controllers + a safety filter do in front of an obstacle, and what NMPC does instead.

## Identity
- Background `#f7f7f4` (warm white, matches the figures), ink `#1f1f1e`, muted `#6b6a64`.
- NMPC blue `#2a78d6`; Kanayama `#eb6834`, Samson `#1baf7a`, SMC `#eda100`; deadlock red `#e34948`.
- Type: Lato (Black for headlines, Bold/Regular for labels).

## Music
120 BPM (beat 0.5 s, bar 2 s), A minor, Am–F–C–G. Every cut lands on a beat. Sparse pad + pluck under the hook, kick enters on the reveal, hats on the stats, and everything resolves on Am for the outro. Cut SFX are soft filtered-noise swells tuned under the music.

## Storyboard (21.0 s, 630 frames @ 30 fps)
| # | Time | Scene | On-screen text | Motion / audio |
|---|---|---|---|---|
| 1 Hook | 0.0–3.0 | Kanayama, Samson and SMC (+CBF-QP) panels side by side, playing as they stall at the obstacle | "Safe? Yes." → "Moving? No." · small: "3 classic controllers + CBF-QP safety filter" · red "DEADLOCK" pills drop on each panel at 2.0 s | Panels slide up staggered; pad + pluck |
| 2 Reveal | 3.0–7.0 | `nmpc_horizon.mp4` sped up: the robot threads both obstacles with its predicted horizon visible | "Meet NMPC-CBF." · "Plans 2 s ahead, every 100 ms." | Hard cut on the beat; kick enters |
| 3 Proof | 7.0–11.0 | Success-rate bars across 60 LiDAR scenarios: NMPC-CBF 100, Samson+CBF-QP 30, Kanayama+CBF-QP 25, SMC+CBF-QP 20 (point-to-point + random-spline means) | "60 LiDAR scenarios." · "100% success. 0 collisions." | Bars grow on beats; hats in |
| 4 Gazebo | 11.0–15.0 | Long-exposure Gazebo trails side by side | "Same code. Gazebo physics." · labels "NMPC-CBF: full figure-8" / "SMC + CBF-QP: cuts across, stops" | Staggered card entrance, slow push-in |
| 5 Speed | 15.0–18.0 | Big counter climbs to "10 ms" | "median solve · N = 20 · 0 missed deadlines" | Counter ticks on 16ths |
| 6 Outro | 18.0–21.0 | Title card + a tiny robot dot tracing an S around two obstacles | "NMPC + CBF on a TurtleBot3 Burger" · "CasADi · IPOPT · ROS 2 Humble · Gazebo" · "AR-521 end-sem project" | Final Am chord rings out |

No personal data appears anywhere; every number comes from the repo's results tables and README.
