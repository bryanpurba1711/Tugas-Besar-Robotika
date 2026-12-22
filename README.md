# Sensorless External Collision Torque Estimation for a Planar Robot Manipulator

**EL4033 Robotics — GMO vs. Neural Uncertainty Torque Estimation (V3)**

Simulation of a vertical-plane two-link manipulator. The classical generalized momentum observer is compared with an MLP uncertainty compensation model and a three-member ensemble.

![Demo preview](demo/preview.png)

[Watch the simulation replay (MP4)](demo/animasi_robot_v3.mp4) · [Download the interactive replay (HTML)](demo/simulator.html)

## Windows reproduction
Download or clone the repository, then open PowerShell in the folder containing `extended.py`. Python 3.14.0 was used for the verified Windows run. Reuse the old environment if its location is known, or create one here:

    python -m venv .venv
    .\.venv\Scripts\python.exe -m pip install -r requirements.txt
    .\.venv\Scripts\python.exe main.py check
    .\.venv\Scripts\python.exe extended.py --out outputs/reproduksi_ulang

The extended command trains three V3 MLPs, calibrates detectors, selects the preferred model on development data and evaluates new test trajectories. It may take several minutes. For a faster reproduction using the provided trained V3 models (no retraining):

    .\.venv\Scripts\python.exe extended.py --reuse-models outputs/reproduksi_v3 --out outputs/reproduksi_ulang

The V2 checkpoint included in baseline/ is the seed-11 reference; its original results are retained separately for historical comparison. Use the same new V3 evaluation protocol for direct comparisons.

## Methods
### Robot dynamics and sensing

The vertical-plane two-revolute-joint (2R) manipulator obeys

$$
M(q)\ddot q+C(q,\dot q)\dot q+g(q)+D\dot q=\tau_m+\tau_{\mathrm{ext}}.
$$

Here, $q$ and $\dot q$ are the joint positions and velocities, $M$ is the inertia matrix, $C\dot q$ is the Coriolis/centrifugal torque, $g$ is the gravity torque, $D\dot q$ is viscous friction, $\tau_m$ is the motor torque, and $\tau_{\mathrm{ext}}$ is the externally injected joint torque. The controller is PD with nominal gravity compensation.

| Nominal parameter | Value |
|---|---:|
| Link 1 / link 2 length | 0.5 / 0.4 m |
| Link 1 / link 2 mass | 2.0 / 1.5 kg |
| Viscous damping per joint | 0.10 N·m·s/rad |
| Gravitational acceleration | 9.81 m/s² |
| Sampling interval | 1 ms |
| Samples per rollout | 10,000 |
| Position / velocity noise standard deviation (nominal) | 0.001 rad / 0.01 rad/s |

Sensorless estimation here means estimating torque without an external force/torque sensor, using measured joint position, joint velocity, and motor torque. Neither estimator receives measured joint acceleration or ground-truth external torque at inference.

### Generalized momentum observer (GMO)

Define nominal generalized momentum $p=M_n(q)\dot q$. With the nominal momentum derivative contribution

$$
\beta=\tau_m+C_n(q,\dot q)^T\dot q-g_n(q)-D_n\dot q,
$$

the observer residual in ideal matched dynamics satisfies $\dot r=K(\tau_{\mathrm{ext}}-r)$. The explicit discrete implementation in this repository uses $r[0]=0$ and

$$
r[k]=(1-K\Delta t)r[k-1]+K\big(p[k]-p[k-1]-\Delta t\,\beta[k-1]\big).
$$

The gain is $K=40\ \mathrm{s}^{-1}$, fixed from V2. Realistic model mismatch and measurement noise also enter the residual, so a raw residual cannot distinguish an external collision from these disturbances perfectly.

The ideal discrete reference $y$ is the observer-bandwidth-filtered external torque:

$$
y[0]=0,\qquad y[k]=(1-K\Delta t)y[k-1]+K\Delta t\,\tau_{\mathrm{ext}}[k-1].
$$

The primary estimation error is evaluated against $y$. Raw error against the actual injected torque is reported as well to expose the effect of observer lag.

### Neural uncertainty torque estimator (GMO + MLP)

The MLP learns the uncertainty correction $u[k]=r[k]-y[k]$ from simulated labeled motion. Its compensated collision torque estimate is

$$
\widehat{\tau}_{\mathrm{ext},f}[k]=r[k]-f_\theta(x[k]).
$$

The 22 causal inputs comprise sine and cosine of the measured joint angles, measured velocities and motor torques, GMO residual, exponential averages of the residual (3, 15, 80 and 450 ms time constants), and exponential averages of delayed motor torque minus nominal viscous friction (80 and 450 ms). No collision flag, true torque, mass scale or future samples are used in the features. The target and collision flag are only used during supervised data preparation.

The network is a two-hidden-layer MLP (64 ReLU units each), with two torque outputs, Adam optimization, learning rate 0.001, batch size 256 and L2 regularization coefficient 0.001. Inputs are standardized using training data only. Train for 40 epochs and retain the checkpoint with minimum validation correction MSE. Every collision and filtered decay sample meeting the training selection rule is retained, alongside every tenth background sample. The ensemble averages the predictions of three independently initialized networks (seeds 11, 22, 33).

The V2 reference uses the same correction concept. V3 expands training diversity, development selection, detector calibration, and evaluation; historical V2 and V3 results generated under different protocols must not be compared directly.

### Training and evaluation protocol

V3 uses 56 independent motion seeds (each generating a clean and collision rollout), mass and noise variation, some independent mass changes and damping variations, weak/strong/short/sinusoidal/joint-specific pulses. The 14 separate checkpoint validation trajectories have the same varied design. All models use the same MLP architecture as V2 (2×64 ReLU). Three training seeds are compared; an ensemble predicts the average of the three predictions. On 4 development motion seeds per scenario, select V2, V3 seed 11 or V3 ensemble by mean collision-window filtered RMSE plus 0.25 times mean clean RMSE. Seed 11 is fixed in advance as the single-model candidate. No test data is used to choose the model.

Calibration uses 30 independent collision-free motions with mass scales .93, 1, 1.07 and nominal noise. The detector confirms an alarm only after n consecutive samples above threshold. For each n in {1,3,5,8,12}, calibrate a threshold against the 95th percentile of maximum confirmed score in 1-second clean blocks. This gives a common nominal calibration operating point (approximately 5% of clean blocks with an alarm); numerical thresholds need not match. Select persistence separately for each method on development data using 1-recall + 0.25×clean alarm occupancy fraction. Freeze all settings before test. Additional thresholds target 1, 5, 10, 20% of nominal calibration blocks to show the detection/false-alarm tradeoff. These probabilities are design choices, not hardware safety requirements.

The final 8 new motion seeds per condition are paired across methods and across scenarios; each collision rollout contains 3 events, paired with a separate collision-free simulation using the same seed. There are 14 scenarios: nominal; ±15% uniform mass; noise×3; weak/strong/short/sinusoidal impulses; joint 1/2 only; simultaneous ±15% mass and noise×3; asymmetric mass/friction; and unseen +25% mass. They are simulation torque injections, not a contact-force model. The 336 events are correlated within trajectories and across scenarios; do not treat them as independent statistical samples.

Detector event recall counts new rising alarm edges strictly inside physical impact windows. Delay is conditional on detected events. Clean metrics use collision-free paired rollouts (no decay contamination). Outside-window alarm occupancy/onsets on collision runs also include observer decay; interpret separately. All test metrics are descriptive; no hardware or physical robot data is claimed.

The streaming implementation maintains observer and filter states and performs one-sample MLP inference including a persistence counter. The output is compared numerically against the full batch estimate; timing includes computations and counter, not sensor I/O, OS scheduling deadlines, robot network, or actuator latency. A 1 ms sampling interval is only a reference budget, not proof of hard real-time operation.

## Verified Windows benchmark results

All four methods below use the same paired held-out V3 rollouts. The ensemble was selected on the independent development set, not on the final test results.

| Method | Filtered RMSE (N·m) | Raw RMSE (N·m) | Clean RMSE (N·m) | Events detected | Mean delay (ms) | Clean alarm occupancy (%) |
|---|---:|---:|---:|---:|---:|---:|
| GMO | 0.884 | 1.415 | 0.877 | 190/336 | 26.36 | 19.50 |
| GMO+MLP V2 | 0.341 | 1.151 | 0.046 | 327/336 | 10.64 | 2.48 |
| V3 seed 11 | 0.304 | 1.129 | 0.036 | 332/336 | 6.77 | 1.27 |
| V3 ensemble | 0.314 | 1.144 | 0.028 | 332/336 | 5.81 | 1.42 |

Mean delay is conditional on detected events. The ensemble detects 98.81% of the simulated events, lowers clean error and mean delay relative to the V2 reference, and has four missed events (two weak and two joint-1-only). Its held-out filtered RMSE is slightly higher than V3 seed 11, and its fraction of clean one-second blocks with an alarm is 15.54%, versus 11.07% for V2. Improvements are therefore not universal. The observed streaming p95 computation time for the ensemble was 144.21 µs on the Windows machine; it is not a hard real-time guarantee.

![Extended benchmark](outputs/reproduksi_v3/extended_comparison.png)

![Detection threshold trade-off](outputs/reproduksi_v3/threshold_tradeoff.png)

See [the detailed results](HASIL_V3.md) and [metrics JSON](outputs/reproduksi_v3/metrics_extended.json) for the complete results.

## Outputs
- metrics_extended.json: development selection, thresholds, detection, RMSE/MAE, clean error, false alarms, per-scenario statistics, latency.
- manifest_extended.json: all configurations and seeds.
- per_rollout.csv, threshold_sweep.csv: supporting data.
- extended_comparison.png and threshold_tradeoff.png: graphics.
- model_v3_seed_*.joblib and training_seed_*.csv: reproducible training artifacts.
- main.py check: basic dynamics, observer, causal features and label isolation.
- HASIL_V3.md summarizes the Windows experiment. The original Windows output is preserved in outputs/reproduksi_v3. Use a different output folder for subsequent runs.

The project remains simulation-based. Results and any reduced accuracy or increased false alarms are reported as observed; improvements are not guaranteed in every scenario.

Optional fixed example plots (after the benchmark):

    .\.venv\Scripts\python.exe plot_examples.py --out outputs/reproduksi_v3

The example seed is fixed at 11000 before inspecting outcomes. "Unseen mass25" means outside the training mass range; the development set includes this scenario, but its final motion seeds are independent.

To repeat timing without recalibrating or retraining, use the separate reproduction folder after running the benchmark:

    .\.venv\Scripts\python.exe measure_streaming.py --out outputs/reproduksi_ulang

This updates only the timing fields. Numerical streaming equivalence is checked automatically.

## Repository structure

| Path | Purpose |
|---|---|
| dynamics.py | Two-link plant, joint torque injection, simulated proprioception |
| estimators.py | GMO, filtered external torque, MLP inputs, training and inference |
| streaming.py | Stateful sample-by-sample inference |
| main.py | Basic numerical and causal checks, historical V2 benchmark |
| extended.py | V3 training, development selection, calibration and held-out benchmark |
| measure_streaming.py | Repeat the sample-level timing experiment |
| plot_examples.py | Plot fixed held-out traces |
| animate_robot.py | Render three fixed held-out scenarios using saved V3 checkpoints |
| export_interactive.py, interactive_template.html | Generate offline interactive replay for all 14 scenarios |
| baseline/ | Reference V2 model and metrics |
| outputs/reproduksi_v3/ | Frozen Windows results, checkpoints and experiment manifest |
| demo/ | Simulation animation and preview |

## Animation

Install FFmpeg and ensure its executable is on PATH, then run:

    .\.venv\Scripts\python.exe animate_robot.py --out outputs/reproduksi_v3

Playback shows measured joint angles and synchronized external torque signals from fixed test seed 11000 (nominal, combined heavy and weak pulse). The graphic highlights the joints receiving simulated injection; it does not infer the physical point of contact. Playback is deliberately slowed. The red background indicates an externally injected torque interval. Alarm labels are computed from the frozen persistence and threshold for each method.

For the interactive replay, open `demo/simulator.html` in a browser (offline). Select a scenario, play/pause, scrub the timeline, or adjust playback speed. Generate the HTML again with:

    .\.venv\Scripts\python.exe export_interactive.py --out outputs/reproduksi_v3

## References

- A. De Luca and R. Mattone, [Sensorless Robot Collision Detection and Hybrid Force/Motion Control](https://doi.org/10.1109/ROBOT.2005.1570247), IEEE ICRA, 2005.
- D. Lim, M.-J. Kim, J. Cha, and J. Park, [MOB-Net: Limb-modularized uncertainty torque learning of humanoids for sensorless external torque estimation](https://doi.org/10.1177/02783649241260428), International Journal of Robotics Research, 2025 ([open preprint](https://arxiv.org/html/2402.11221v2), Sections 3.4 and 4.3). V3 adapts uncertainty compensation to a 2R model using an MLP ensemble; it is not a reproduction of the humanoid GRU implementation.

## Generative AI declaration

ChatGPT was used to assist with algorithm implementation, experiment design, code revisions, analysis, documentation and animation. The Windows benchmark was reproduced by a project member. The work is a simulation and does not claim physical robot validation.
