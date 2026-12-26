# Predictive Self-Calibrating Tremor Spoon

A low-cost (~$50) tremor-stabilizing spoon for essential tremor and Parkinson's tremor.
Cheap stabilizing spoons fail on real tremor (4–12 Hz) because they react too late. This spoon
**measures its own delay**, **predicts the tremor**, and **keeps re-tuning itself** during use.

**Start here: [BUILD_GUIDE.md](BUILD_GUIDE.md)** — parts & cost, wiring, 3D printing, assembly, code, experiments.

| Folder | Contents |
|---|---|
| `firmware/TremorSpoon/` | main spoon code (XIAO ESP32-S3, 2× MPU-6050, 2× micro servos) |
| `firmware/DelayTest/` | Experiment 1: measure a servo's delay with one MPU-6050 |
| `sim/` | simulation of the same algorithm (pure Python) |
| `cad/` | parametric 3D model generator (pure Python) → `out_v2/*.stl` |
| `out_v2/` | printable STL files + assembly pictures |
| `analysis/` | trial logger + analysis scripts (tables, charts, 95% CIs) |
| `v1_handle/` | first handle prototype (Uno + breadboard), kept for the project log |

Prior work this builds on: adaptive Fourier tremor models (WFLC, Riviere et al., 1998).
