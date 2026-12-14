# CLAUDE.md

## What this is

Official code for **L2E: Lasers to Events for 6-DoF Extrinsic Calibration of Lidars and Event Cameras**
(Ta et al., ICRA 2023). The event camera sees the lidar's 905 nm laser returns; accumulating events in a
static scene gives an image of the laser pattern. The 6-DoF lidar-to-camera extrinsics are then found by
maximizing the mutual information (MI) between the projected lidar intensities and the event-image
intensities over many scenes (scipy `minimize`, SLSQP by default, bounded around a CAD seed).

Pure Python 3 (numpy, scipy, opencv, fire, tqdm). No GPU, no neural networks.

## Layout

- `optimize.py` - CLI (`fire`): `python optimize.py <images> <lidar_scans> <output_dir> [--optimizer SLSQP] ...`.
  Loads `config/config.json` (intrinsics `K`, `D` and seed extrinsics, key `cam`) and `config/optimizer.json`
  (per-optimizer options) **relative to the current working directory**; writes `<timestamp>_<key>.json`
  with the optimized `x` (t_x, t_y, t_z, Rodrigues vector by default) and the final (negative) MI `fun`.
- `utilities.py` - projection (`project_points_to_image`), joint histograms (`calc_joint_hist`), KDE smoothing
  (`get_kde_convolve`), MI (`calculate_mutual_information`) and the objective `get_mutual_information`
  (returns -MI summed over all scenes).
- `extract.py` - turns rosbags (`/prophesee/camera/cd_events_buffer`, `/rslidar_points`) into
  `event/<scene>.png` (accumulated event counts, first 10000 buffers) and `lidar/<scene>.txt` (x,y,z,intensity CSV).
  Needs ROS 1 (`rosbag`, `sensor_msgs`); not part of the Docker image.
- `requirements.txt` (pip, Python 3.8), `environment.txt` (conda explicit list incl. ROS for `extract.py`).

Data format: `<root>/event/sceneNN.png` and `<root>/lidar/sceneNN.txt` with matching stems. The authors'
sample data (`sample_data.zip`, 282 MB, Google Drive id `1QuxNBCBNYBv8LCTTewQFRE_vFg0PBBeS`) has 93 scenes
(1280x720 event images, ~75k lidar points each).

## Build / run (without Docker)

```bash
pip install -r requirements.txt
gdown https://drive.google.com/uc?id=1QuxNBCBNYBv8LCTTewQFRE_vFg0PBBeS && unzip sample_data.zip
python optimize.py scenes/event scenes/lidar results/
```

Runtime is dominated by the objective (one pass over all scenes per evaluation; SLSQP with a 3-point
Jacobian needs ~300-500 evaluations): measured on 3 CPU cores, 40 scenes ~8.5-14 min, all 93 scenes ~22 min.

## Docker (replication)

Files added for the replication (upstream files untouched): `Dockerfile`, `.dockerignore`,
`docker/run_demo.sh`, `docker/demo.py`, this `CLAUDE.md`.

```bash
docker build -t osrr/kev-in-ta__l2e:demo .
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/kev-in-ta__l2e:demo                 # downloads the sample data
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/kev-in-ta__l2e:demo  # <data>/scenes/{event,lidar}
```

- Base `python:3.8-slim-bullseye`; all pins from `requirements.txt` except `opencv-python`, replaced by the same
  version of `opencv-python-headless` (no apt packages needed); `gdown` for the sample data. Runs as user `l2e`.
- `docker/demo.py`: sub-samples 40 of the 93 scenes (as in the paper, fixed RNG seed), runs `optimize.py`
  (in a work dir holding a copy of `config/`) from the CAD seed, then from a perturbed seed (+5.8 cm, 2 deg), and prints both MI improvements and how close the perturbed
  run gets to the CAD-seed result; ends with `[demo] RESULT: PASS|FAIL`. Env vars: `L2E_DATA`,
  `L2E_MAX_SCENES` (40; 0 = all 93), `L2E_SAMPLE_SEED`, `L2E_PERTURB`, `L2E_OPTIMIZER`, `L2E_OUTPUT`, `L2E_TRANS_TOL`, `L2E_ROT_TOL`.
- The default demo takes ~25 min; `L2E_MAX_SCENES=5` gives a ~2-3 minute smoke test.
- When mounting a host folder for `L2E_OUTPUT`, run with `-u $(id -u):$(id -g)` so the files belong to you.
