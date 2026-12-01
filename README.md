# Stripe-based RIS Optimization for UAV Communications and Sensing

[![arXiv](https://img.shields.io/badge/arXiv-2606.07026-b31b1b.svg)](https://arxiv.org/abs/2606.07026)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

MATLAB code for the simulation results of

> B. A. Çelebi, S. Kayraklık, O. Salan, İ. Hökelek, A. E. Pusane, and A. Görçin,
> **"A Novel Stripe-based RIS Optimization for UAV Communications and Sensing in
> Low-Altitude Wireless Networks,"** arXiv:2606.07026, 2026.
> [[arXiv]](https://arxiv.org/abs/2606.07026)

<p align="center">
  <img src="docs/uav_tracking.gif" alt="Stripe-based RIS tracking of a UAV: 3D trajectory, RIS configuration and received SNR" width="100%">
</p>

## Overview

In the far field, the optimal phase profile of a reconfigurable intelligent surface (RIS) is a linear
phase ramp, so the phase difference between adjacent elements is the same across the surface.
The proposed method does not optimize each element separately. It searches only
the two phase gradients $(\Delta_x, \Delta_y)$ and builds the 1-bit configuration from them:

$$
\phi_{m,n} = m\,\Delta_x + n\,\Delta_y, \qquad
w_{m,n} = \begin{cases} +1, & \phi_{m,n} \bmod 360^\circ \notin [90^\circ, 270^\circ) \\ -1, & \text{otherwise} \end{cases}
$$

This produces a *stripe* pattern. The gradients are found by a two-stage search that uses
received power only: a coarse grid of $C \times C$ points, then a fine grid of $F \times F$ points
around the best coarse point. For a constant bit-flip rate, the number of power measurements grows
as $\mathcal{O}(\sqrt{N})$, compared with $\mathcal{O}(N)$ for element-wise iterative search. Each
group update changes many elements at once, so the method also stays robust at low SNR.

<p align="center">
  <img src="docs/stripe_search.gif" alt="Coarse and fine stages of the stripe-based search over the phase gradients" width="100%">
</p>
<p align="center"><sub>The two-stage search for a static UAV (<code>examples/animate_stripe_search.m</code>).
White dots are coarse probes and red dots are fine probes. The background is the noiseless SNR
over (Δ<sub>x</sub>, Δ<sub>y</sub>). The second bright peak is the mirror lobe caused by 1-bit quantization.</sub></p>

For a moving UAV, the same parameterization becomes a tracker. The algorithm searches a small window
around the previous gradients, either directly (*Simple*), around a Kalman-filter prediction
(*Kalman Aided*), or with extremum seeking control (*ESC Aided*). Because the tracked gradients
determine the UAV direction, the RIS also gives an elevation and azimuth estimate as a sensing output.

## Repository structure

```
src/                            Core simulation model
  RIS.m                         1-bit RIS: stripe generation, stripe/iterative optimizers,
                                best 1-bit configuration, SNR, radiation pattern
  TX.m                          Base station (fixed position, transmit power)
  RX.m                          UAV receiver (noise power, trajectories incl. SE(3) helix)
examples/
  quick_start.m                 Single-scenario demo (runs in seconds)
  animate_stripe_search.m       Creates docs/stripe_search.gif
  animate_uav_tracking.m        Creates docs/uav_tracking.gif
simulations/                    Scripts that reproduce the figures of the paper
  fig03_ris_phase_configuration.m
  fig04_05_snr_vs_distance.m
  fig06_complexity_vs_ris_size.m
  fig07_snr_loss_vs_ris_size.m
  fig08_11_uav_tracking.m       (uses plot_tracking_results.m, plot_tracking_boxplots.m)
  plot_boxplots_combined.py     Paper-style combined boxplots for Figs. 10-11
```

## Requirements

- MATLAB (tested with R2024b; R2022a or newer is recommended)
- Statistics and Machine Learning Toolbox, only for the `boxplot` calls in `plot_tracking_boxplots.m`
- Optional: Python 3 with `numpy`, `scipy`, `matplotlib` for `plot_boxplots_combined.py`

## Quick start

```matlab
cd examples
quick_start
```

```
Continuous-phase upper bound :  37.04 dB
Best 1-bit configuration     :  33.10 dB
Stripe-based (C = F = 15)    :  33.05 dB  (450 measurements, ...)
Iterative 1x1                :  10.28 dB  (1152 measurements)
```

Minimal API usage:

```matlab
addpath('src');
ris = RIS(24, 24, [0 0 0], 3.6e9);          % 24x24 elements, 3.6 GHz
tx  = TX([100, 0, 0], 60, ris);             % [r (m), theta (deg), phi (deg)], 60 dBm
rx  = RX([200, 20, 20], -95, ris);          % UAV position, -95 dBm noise power
[ris_opt, logs] = ris.optimizeStripe(tx, rx, 15, 15);   % C = F = 15
snr_dB = ris_opt.computeSNR(tx, rx);
```

Positions are given in spherical coordinates relative to the RIS centre: `r` is the distance,
`theta` is the angle from the RIS normal (the x-axis), and `phi` is the azimuth in the RIS (yz) plane.

## Reproducing the figures

Run each script from any folder; the scripts add `src/` to the path themselves.

| Paper figure | Script | Notes |
|---|---|---|
| Fig. 3 – continuous vs. 1-bit phase configuration (32×32) | `fig03_ris_phase_configuration.m` | seconds |
| Fig. 4 – average SNR vs. UAV-RIS distance | `fig04_05_snr_vs_distance.m` | 1000 Monte Carlo runs, several hours; reduce `monte_carlo_iter` for a quick check |
| Fig. 5 – radiation patterns of all methods | `fig04_05_snr_vs_distance.m` | produced by the same run |
| Fig. 6 – optimization runtime vs. RIS size (10 ms per power measurement) | `fig06_complexity_vs_ris_size.m` | seconds |
| Fig. 7 – SNR loss under phase-gradient errors (analysis + simulation) | `fig07_snr_loss_vs_ris_size.m` | averages over a 360×360 gradient grid, can take a long time |
| Fig. 8 – 3D UAV trajectory | `fig08_11_uav_tracking.m` | minutes |
| Fig. 9 – SNR during the trajectory (Simple / Kalman Aided / ESC Aided) | `fig08_11_uav_tracking.m` | |
| Figs. 10–11 – Δ and angular error boxplots | `fig08_11_uav_tracking.m`, then `python simulations/plot_boxplots_combined.py` | MATLAB also draws the individual boxplots |

Figs. 1–2 are schematic diagrams. Figs. 12–14 report outdoor measurements with a real RIS prototype.
The measurement data are not part of this repository.

Main simulation parameters (Section V of the paper): 3.6 GHz carrier, 24×24 RIS with λ/2 spacing,
−95 dBm noise power, BS at `[100, 0, 0]` with 60 dBm (Figs. 4–5). In the tracking scenario
(Figs. 8–11), the BS is at `[300, 0, 0]` with 70 dBm, the flight lasts 30 s, and power is measured
every 10 ms. The trackers use $N_f = 5$; the ESC uses a dither amplitude of 1.5°,
frequencies of (35, 28) Hz, a 7-sample averaging window, and a gain of 0.4.

Since the simulations are Monte Carlo based, the curves vary slightly from run to run.
Fix the seed with `rng(...)` for repeatable output.

## Results

Selected figures from the paper (created by the scripts in `simulations/`).

**Average SNR versus UAV-RIS distance (Fig. 4).** The stripe-based search stays within a fraction of
a dB of the best 1-bit configuration. The element-wise iterative searches lose more as the received
power per element falls below the noise floor.

<p align="center"><img src="docs/snr_vs_distance.png" alt="SNR versus distance" width="80%"></p>

**Radiation patterns (Fig. 5)** of the configurations found by each method, with the UAV at 5·d<sub>FF</sub>.
The red arrow marks the UAV direction.

<p align="center"><img src="docs/radiation_patterns.png" alt="Radiation patterns" width="90%"></p>

**SNR along the UAV trajectory (Fig. 9)** for the three trackers.

<p align="center"><img src="docs/tracking_snr.png" alt="SNR during UAV tracking" width="80%"></p>

## Citation

If you use this code, please cite:

```bibtex
@article{celebi2026stripe,
  title   = {A Novel Stripe-based {RIS} Optimization for {UAV} Communications and Sensing
             in Low-Altitude Wireless Networks},
  author  = {{\c{C}}elebi, Burak Ahmet and Kayrakl{\i}k, Sefa and Salan, Onur and
             H{\"o}kelek, {\.I}brahim and Pusane, Ali Emre and G{\"o}r{\c{c}}in, Ali},
  journal = {arXiv preprint arXiv:2606.07026},
  year    = {2026}
}
```

## License

The code is released under the [MIT License](LICENSE).
