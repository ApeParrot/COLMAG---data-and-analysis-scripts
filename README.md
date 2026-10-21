# COLMAG Data and Analysis Scripts

MATLAB analysis code and experiment assets for COLMAG studies on magnetic sensing in collaborative robotics.

This repository combines:
- experiment datasets across multiple acquisition sessions,
- MATLAB scripts used for analysis, visualization, and figure generation,
- helper functions for plotting and statistical processing,
- ROS bag recordings and derived `.mat` outputs for selected studies.

The codebase covers several experiment families, including avoidance, safety, guidance, magnetic tracking, calibration, and learning-based magnetic-field estimation.

## Important note about data download

Large data assets in this repository are tracked with **Git LFS**.

That means `.csv`, `.bag`, and `.mat` files may appear as small text pointer files if you downloaded the repository as a ZIP archive or exported it without fetching LFS objects. In that case, you do **not** yet have the actual experimental data.

**To obtain the real files, use Git LFS in a cloned checkout**:

```bash
git lfs install
git clone <repo-url>
cd <repo-folder>
git lfs pull
```

Tracked extensions in this repository:
- `.csv`
- `.bag`
- `.mat`

## Repository layout

```text
.
├── README.md
├── LICENSE
├── testScript.m
├── scripts/
│   ├── Avoidance_data_analysis_01.m
│   ├── Avoidance_data_analysis_02.m
│   ├── Avoidance_data_analysis_03.m
│   ├── Avoidance_data_analysis_04.m
│   ├── Avoidance_data_analysis_05.m
│   ├── Avoidance_data_analysis_06.m
│   ├── Demo_Analysis.m
│   ├── Dynamic_Calibration_Bdata_analysis.m
│   ├── Dynamic_Calibration_Bdata_analysis2.m
│   ├── Guidance_data_analysis_01.m
│   ├── Guidance_data_analysis_02.m
│   ├── Guidance_data_analysis_03.m
│   ├── Magnet_Tracking_analysis.m
│   ├── Safety_data_analysis_01.m
│   ├── Safety_data_analysis_02.m
│   ├── Safety_data_analysis_03_detect.m
│   ├── Safety_data_analysis_03_plot.m
│   ├── Safety_data_analysis_04.m
│   ├── Safety_data_analysis_05.m
│   ├── DataViewer_disturbancesquantitative.m
│   └── StaticCalibrationPanel.m
├── dependencies/
│   ├── dabarplot.m
│   ├── daboxplot.m
│   ├── daviolinplot.m
│   ├── gkdeb.m
│   ├── Levenetest.m
│   ├── SpectralArcLength.m
│   ├── swtest.m
│   └── plot2svg-master/
└── data/
    ├── session_01/
    │   ├── avoidance_exp/
    │   ├── demo_experiment/
    │   ├── experiments_mod_1/
    │   ├── experiments_mod_2/
    │   └── safety_experiments/
    ├── session_02/
    ├── session_03/
    │   └── DataStop/
    │       ├── 08ms/
    │       ├── 09ms/
    │       └── 10ms/
    ├── session_04/
    │   ├── 1_0ms/
    │   └── Reference/
    ├── session_05/
    ├── session_06/
    └── disturbances/
```

## Data summary

The repository currently references **129 Git LFS-tracked data files** for an approximate total payload of **7.89 GiB**.

| Session | Main contents | Files | Approx. size* |
|---|---|---:|---:|
| `session_01` | Avoidance, demo, guidance, and safety CSV logs | 33 | 3.02 GiB |
| `session_02` | Avoidance, calibration, and magnetic-tracking CSV logs | 15 | 3.54 GiB |
| `session_03` | Stop-response CSV batches (`08ms`, `09ms`, `10ms`) plus the cleaned-trial `.mat` output of `Safety_data_analysis_03_detect.m` | 57 | 0.78 GiB |
| `session_04` | ROS bag files for stop/safety experiments | 13 | 0.19 GiB |
| `session_05` | ROS bag + neural-network result file | 2 | 0.06 GiB |
| `session_06` | ROS bag + derived tremor/statistics MAT files | 3 | 0.02 GiB |
| `disturbances` | CSV logs of common metallic/electromagnetic objects (driller, crimper, hammer, caliper, wrenches, phone) approached near the detector for disturbance-rejection characterization (Table S2) | 6 | 0.28 GiB |

\* Sizes are estimated from Git LFS metadata.

## Script overview

### Avoidance analysis

| Script | Purpose |
|---|---|
| `Avoidance_data_analysis_01.m` | Segment and visualize avoidance trajectories for selected conditions. |
| `Avoidance_data_analysis_02.m` | Compare avoidance performance with compact summary plots. |
| `Avoidance_data_analysis_03.m` | Run statistical analysis for radius-based avoidance experiments. |
| `Avoidance_data_analysis_04.m` | Extend avoidance analysis with timing and velocity features. |
| `Avoidance_data_analysis_05.m` | Study avoidance behavior versus obstacle distance/radius. |
| `Avoidance_data_analysis_06.m` | Reconstruct and visualize a 2D velocity field from avoidance trials. |

### Safety analysis

| Script | Purpose |
|---|---|
| `Safety_data_analysis_01.m` | Segment and visualize safety experiment trajectories. |
| `Safety_data_analysis_02.m` | Compare stop distance and stop time across conditions. |
| `Safety_data_analysis_03_detect.m` | Load the 1 m/s stop-distance trials, automatically detect and flag defective/outlier trials (documented speed and duration criteria), and save the cleaned trial data. Run this first. |
| `Safety_data_analysis_03_plot.m` | Load the cleaned trial data saved by `Safety_data_analysis_03_detect.m` and produce the representative profile plots and the stop-distance-vs-speed statistical comparison. Performs no trial selection of its own. |
| `Safety_data_analysis_04.m` | Analyze stop behavior directly from ROS bag recordings. |
| `Safety_data_analysis_05.m` | Analyze the 0.8/0.9/1.0 m/s dynamic ("hand in workspace") and 1.0 m/s static-object stop-distance trials, applying a documented, automatic trial-selection criterion to retain 10 representative trials per condition. |

### Guidance and demo analysis

| Script | Purpose |
|---|---|
| `Guidance_data_analysis_01.m` | Analyze guidance study results, including questionnaire and trajectory metrics. |
| `Guidance_data_analysis_02.m` | Compare completion-time behavior between guidance modalities. |
| `Guidance_data_analysis_03.m` | Extract tremor/vibration metrics from still segments in ROS bag data. |
| `Demo_Analysis.m` | Inspect one demo recording and visualize end-effector motion and state evolution. |

### Tracking, calibration, and learning

| Script | Purpose |
|---|---|
| `Magnet_Tracking_analysis.m` | Aggregate 3D magnetic tracking performance and computation-time trends. |
| `StaticCalibrationPanel.m` | Perform static magnetometer calibration and visualize ellipsoid correction. |
| `Dynamic_Calibration_Bdata_analysis.m` | Compare dynamically calibrated and non-calibrated magnetic-field measurements. |
| `Dynamic_Calibration_Bdata_analysis2.m` | Build an LSTM-based pipeline for magnetic-field estimation from robot-link motion. |
| `DataViewer_disturbancesquantitative.m` | Quantify disturbance rejection against common metallic/electromagnetic objects and reproduce the peak field / peak R2 / average R2 / misclassification summary in Table S2. |

### Utility

| Script | Purpose |
|---|---|
| `testScript.m` | Smoke-test the repository by running the scripts in test mode. |

### MATLAB

The script headers indicate the project was tested on **MATLAB R2025b**. In practice, many scripts should also run on earlier releases, but scripts using modern name-value syntax are best suited to **R2021a or newer**.

### Toolboxes Requirements

Toolbox requirements vary by script. Across the repository, the following toolboxes are used:
- Signal Processing Toolbox
- Statistics and Machine Learning Toolbox
- Curve Fitting Toolbox
- ROS Toolbox
- Sensor Fusion and Tracking Toolbox
- Navigation Toolbox
- System Identification Toolbox
- Deep Learning Toolbox

Not every script needs every toolbox. Check the header at the top of the specific script you want to run.

### Included helper functions

The `dependencies/` folder contains local plotting and statistics helpers used by the scripts, including:
- `dabarplot`
- `daboxplot`
- `daviolinplot`
- `gkdeb` (Gaussian kernel density estimation with bounded support)
- `swtest`
- `Levenetest`
- `SpectralArcLength`
- `plot2svg`

## Quick start

1. Fetch the repository with **Git LFS** so that the real data files are available.
2. Open MATLAB in the **repository root**.
3. Run the smoke test:

```matlab
testScript
```

4. Run a specific analysis script from the `scripts/` folder, for example:

```matlab
run("scripts/Magnet_Tracking_analysis.m")
run("scripts/Avoidance_data_analysis_01.m")
```

Make sure to be in the script folder path when running the scripts individually. Make sure also that the workspace is clear from the test flag variable (if not sure, run clear before running the script).
Most scripts expose user-editable configuration variables near the top of the file, such as selected trial index, file name, condition, or visualization options.

## Notes on usage

- Several scripts assume the repository structure is preserved exactly as provided.
- Some analyses rely on **interactive selections** (`ginput`) or manual point picking.
- `Dynamic_Calibration_Bdata_analysis2.m` can be computationally expensive when training is enabled.
- Some scripts work on CSV telemetry, while others require ROS bag files and precomputed `.mat` outputs.
- File and folder naming is part of the workflow, so renaming data assets may break hard-coded references.

## Reproducibility notes

- The repository is organized primarily by **session**, not by publication figure.
- Data-processing choices such as trimming, smoothing, segment selection, and condition selection are implemented inside the scripts.
- The script headers provide a useful starting point for understanding each file's goal, dependencies, and expected outputs.

## License

This project is released under the **MIT License**. See [`LICENSE`](LICENSE) for details.

## Citation

If this repository contributes to your work, please cite the associated publication:

> F. Masiero et al., *Human-Aware Motion Framework Exploiting Magnetic Sensing in Collaborative Robotics*.