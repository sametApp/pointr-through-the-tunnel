# pointr-through-the-tunnel

PointR **"Sr. R&D Engineer, Positioning — Through the Tunnel"** case study (**v3 Lean MVP**).

## Architecture Summary

This repository uses a **dual-environment, single shared codebase** (`src/tunnel_pos/`) workflow:

- **Kaggle (Training & Replay):** Uses a 6–8 drive Google Smartphone Decimeter Challenge (GSDC) mini-slice for parameter calibration, GRU training, and offline replay.
- **Local (Visualization):** Consumes pickle-free artifacts from `artifacts/` in an interactive visual tunnel simulator.

### Core Pipeline Components (v3 Lean MVP)

- **Method 1 — Lean 1D EKF (`[s, v, b_a]`):** Longitudinal state estimation along the tunnel axis with a 30–60 s pre-tunnel warm-up.
- **Method 2 — Single-Focus GRU (`Δv`):** Predicts velocity increments (`Δv`) followed by trapezoidal position integration and an empirical uncertainty curve.
- **Shared Layers:** Simplified 50 Hz causal `SensorSynchronizer` (monotonic `Δt`, single initial offset, discrete `has_new_gps`, `imu_gap`), lateral-projection map matching, and smooth GPS recovery.

> **Deferred Scope:** Advanced topics intentionally excluded from the v3 MVP (such as ZUPT, dynamic 3D AHRS, LSTM/hybrid architectures, longitudinal curvature map matching, etc.) are tracked separately in a "Future Possible Improvements" document under `docs/`.

## Directory Structure

```text
pointr-through-the-tunnel/
├── README.md                     # Project overview, v3 MVP scope, setup, and Kaggle -> Local flow
├── .gitignore                    # Python, PyTorch cache, checkpoints, raw data, and archive exclusions
├── pyproject.toml                # Minimal editable-install package definition for src/tunnel_pos
├── configs/
│   └── default_config.json       # v3 MVP default parameter template (50 Hz, 45 s warm-up, GRU, recovery)
├── src/
│   └── tunnel_pos/
│       └── __init__.py           # Shared core positioning package
├── kaggle/                       # Kaggle .ipynb notebook(s) and upcoming workflow guide
├── simulator/                    # Phase 2 interactive local visual tunnel simulator
├── artifacts/                    # Pickle-free outputs from Kaggle (.pt state_dict, .json, 1–2 test drives)
├── data/                         # Local raw/intermediate datasets (gitignored except .gitkeep)
├── docs/                         # Technical proposal (v3), Future Improvements, and final write-up
└── tests/                        # Unit tests
```

## Setup & Kaggle -> Local Workflow

### Local Editable Install

```bash
pip install -e .
# With test dependencies:
pip install -e ".[dev]"
```

### Kaggle Notebook Setup

Clone the repository inside a Kaggle notebook session and install the shared `tunnel_pos` package in editable mode so `import tunnel_pos` works directly:

```bash
git clone https://github.com/sametApp/pointr-through-the-tunnel.git
cd pointr-through-the-tunnel
pip install -e .
```

The Kaggle notebook(s) and accompanying workflow guide will live in `kaggle/`. Exported pickle-free weights (`.pt` `state_dict`), metrics/config `.json` files, and sample test drives are placed in `artifacts/` for local simulation.

## AI Usage Disclosure

_To be completed._
