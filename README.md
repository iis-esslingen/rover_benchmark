<h1 align="center">
  The ROVER Visual SLAM Benchmark
</h1>


<h1 align="center">
    
  ![Cover Figure](assets/cover-figure.png)
  
  
[![Project Page](https://img.shields.io/badge/Project-Page-green.svg?style=plastic)](https://iis-esslingen.github.io/rover/)
[![IEEE Xplore](https://img.shields.io/badge/IEEE-Xplore-blue.svg?style=plastic)](https://ieeexplore.ieee.org/document/11024241)
[![arXiv](https://img.shields.io/badge/arXiv-2412.02506-b31b1b.svg?style=plastic)](https://arxiv.org/abs/2412.02506)
[![Hugging Face](https://img.shields.io/badge/Hugging%20Face-FFD21E?logo=huggingface&logoColor=000)](https://huggingface.co/datasets/iis-esslingen/ROVER)

</h1>

<br>


## News <a name="news"></a>
- **`[2024/12/05]`** Initial code release.
- **`[2025/05/20]`** ROVER is accepted to IEEE Transactions on Robotics.
- **`[2025/05/25]`** Dataset released on [HuggingFace](https://huggingface.co/datasets/iis-esslingen/ROVER) and our [data server](https://fdm.hs-esslingen.de/schmidt2025rover/). See Utility section for HuggingFace [download script](https://github.com/iis-esslingen/rover_benchmark/blob/main/utils/download.py).
- **`[2025/09/27]`** ROVER is integrated in [VSLAM-LAB](https://github.com/VSLAM-LAB/VSLAM-LAB) framework.

## Getting Started
The only required software is [Docker](https://www.docker.com/). Each SLAM method comes with its own Docker container, making setup straightforward. We recommend using VSCode with the Docker extension for an enhanced development experience. Additionally, we provide a Docker container with tools for evaluating and handling the ROVER dataset.

When running the Dockerfiles, the first step is to navigate to the directory where the dataset is stored, as it will be mounted inside the Docker container.

Tested on Ubuntu 20.04 and 22.04 with CUDA versions 11 and 12, using NVIDIA GPUs including the RTX 4090, A5000, and A6000.

## Dataset
The dataset can be found on [HuggingFace](https://huggingface.co/datasets/iis-esslingen/ROVER) and on our [data server](https://fdm.hs-esslingen.de/schmidt2025rover/).

## SLAM Methods
Each method is available as a Docker container. When running the Dockerfiles, the first step is to enter the directory where the dataset is stored, as it will be mounted inside the Docker container.

<details><summary>DPVO & DPV-SLAM</summary>

We are using [our fork](https://github.com/iis-esslingen/DPV-SLAM) of the official [DPVO / DPV-SLAM](https://github.com/princeton-vl/DPVO) implementation. 
  
**Note:** The container currently does not support visualization.

Example to run the application and evaluation:

```bash
python evaluate_rover.py \
    --base_data_path /garden_small/2023-08-18 \
    --ground_truth_path /garden_small/2023-08-18/ground_truth.txt \
    --output_path ./rover_trajectories \
    --cameras d435i t265 pi_cam \
    --trials 5
```

#### Parameters:

-  `base_data_path`: Specifies the base directory of the dataset sequence.
-  `ground_truth_path`: Path to the ground truth file for the selected dataset sequence.
-  `output_path`: Directory where the resulting trajectories will be stored.
-  `cameras`: List of cameras to be used for the evaluation. Choices: `d435i`, `t265`, or `pi_cam`.
-  `trials`: The number of trials to execute for the evaluation.

To enable Loop Closing for DPV-SLAM, add the argument: `--opts LOOP_CLOSURE True`.

</details> 

<details><summary>DROID-SLAM</summary>

We are using [our fork](https://github.com/iis-esslingen/DROID-SLAM) of the official [DROID-SLAM](https://github.com/princeton-vl/DROID-SLAM) implementation. 

Separate scripts are provided for each camera in the `DROID-SLAM/evaluation_scripts` folder, namely `test_rover_d435i.py`, `test_rover_pi-cam-02.py`, and `test_rover_t265.py`.

Example to run the application and evaluation:

```bash
python evaluation_scripts/test_rover_d435i.py \
    --data_path /garden_small/2023-08-18 \
    --ground_truth_path /garden_small/2023-08-18/ground_truth.txt \
    --output_path ./rover_trajectories
```

#### Parameters:

-  `base_data_path`: Specifies the base directory of the dataset sequence.
-  `ground_truth_path`: Path to the ground truth file for the selected dataset sequence.
-  `output_path`: Directory where the resulting trajectories will be stored.

To test DROID-SLAM in RGBD mode (Camera D435i), add the flag `--depth`, for Stereo mode (Camera T265) add `--stereo`.

</details>


<details><summary>OpenVINS</summary>

We are using [our fork](https://github.com/iis-esslingen/OpenVINS) of the official [OpenVINS](https://github.com/rpng/open_vins) implementation. 

To launch the application:

```bash
roslaunch ov_msckf <launch_file> \
    do_bag:=<do_bag> bag:=<bag> \
    do_save_traj:=<do_save_traj> \
    traj_file_name:=<traj_file_name>
```

#### Parameters:

- `launch_file`: Specifies the launch file to use. Choices include:
    - `rover_mono-inertial_d435i_external.launch`
    - `rover_mono-inertial_d435i_internal.launch`
    - `rover_mono-inertial_pi-cam-02_external.launch`
    - `rover_mono-inertial_t265_external.launch`
    - `rover_mono-inertial_t265_internal.launch`
    - `rover_stereo-inertial_t265_external.launch`
    - `rover_stereo-inertial_t265_internal.launch`

- `do_bag`: *(Optional)* Specifies whether to replay a bag. Set to either:
    - `true`: To replay a bag.
    - `false`: To not replay a bag.

- `bag`: *(Optional)* Specifies the path to the rosbag file.

- `do_save_traj`: *(Optional)* Specifies whether to save a predicted trajectory. Set to either:
    - `true`: To save the trajectory.
    - `false`: To not save the trajectory.

- `traj_file_name`: *(Optional)* Specifies the file path where the estimated trajectory should be saved.

</details>


<details><summary>VINS-Fusion</summary>

We are using [our fork](https://github.com/iis-esslingen/VINS-Fusion) of the official [VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion) implementation. 

To launch the application:

```bash
roslaunch vins <launch_file> \
    do_bag:=<do_bag> bag:=<bag> \
    do_save_traj:=<do_save_traj> \
    traj_file_name:=<traj_file_name> \
    do_lc:=<enable_loop_closing>
```

#### Parameters:

- `launch_file`: Specifies the launch file to use. Choices include:
    - `rover_mono-inertial_d435i_external.launch`
    - `rover_mono-inertial_d435i_internal.launch`
    - `rover_mono-inertial_pi-cam-02_external.launch`
    - `rover_mono-inertial_t265_external.launch`
    - `rover_mono-inertial_t265_internal.launch`
    - `rover_stereo_t265.launch`
    - `rover_stereo-inertial_t265_external.launch`
    - `rover_stereo-inertial_t265_internal.launch`

- `do_bag`: *(Optional)* Specifies whether to replay a bag. Set to either:
    - `true`: To replay a bag.
    - `false`: To not replay a bag.

- `bag`: *(Optional)* Specifies the path to the rosbag file.

- `do_save_traj`: *(Optional)* Specifies whether to save a predicted trajectory. Set to either:
    - `true`: To save the trajectory.
    - `false`: To not save the trajectory.

- `traj_file_name`: *(Optional)* Specifies the file path where the estimated trajectory should be saved.

- `do_lc`: *(Optional)* Specifies whether to enable loop closing. Set to either:
    - `true`: To enable loop closing.
    - `false`: To disable loop closing.

</details>


<details><summary>SVO-Pro</summary>

We are using [our fork](https://github.com/iis-esslingen/SVO-Pro) of the official [SVO-Pro](https://github.com/uzh-rpg/rpg_svo_pro_open) implementation. 

To launch the application:

```bash
roslaunch svo_ros <launch_file> \
    do_bag:=<do_bag> bag:=<bag> \
    do_save_traj:=<do_save_traj> \
    traj_file_name:=<traj_file_name> \
    do_lc:=<enable_loop_closing>
```

#### Parameters:

- `launch_file`: Specifies the launch file to use. Choices include:
    - `rover_mono_d435i.launch`
    - `rover_mono_pi-cam-02.launch`
    - `rover_mono_t265.launch`
    - `rover_mono-inertial_d435i_external.launch`
    - `rover_mono-inertial_d435i_internal.launch`
    - `rover_mono-inertial_pi-cam-02_external.launch`
    - `rover_mono-inertial_t265_external.launch`
    - `rover_mono-inertial_t265_internal.launch`
    - `rover_stereo_t265.launch`
    - `rover_stereo-inertial_t265_external.launch`
    - `rover_stereo-inertial_t265_internal.launch`

- `do_bag`: *(Optional)* Specifies whether to replay a bag. Set to either:
    - `true`: To replay a bag.
    - `false`: To not replay a bag.

- `bag`: *(Optional)* Specifies the path to the rosbag file.

- `do_save_traj`: *(Optional)* Specifies whether to save a predicted trajectory. Set to either:
    - `true`: To save the trajectory.
    - `false`: To not save the trajectory.

- `traj_file_name`: *(Optional)* Specifies the file path where the estimated trajectory should be saved.

- `do_lc`: *(Optional)* Specifies whether to enable loop closing. Set to either:
    - `true`: To enable loop closing.
    - `false`: To disable loop closing.

</details>


<details><summary>ORB-SLAM3</summary>

We are using [our fork](https://github.com/iis-esslingen/ORB-SLAM3) of the [ORB-SLAM3 ROS Wrapper](https://github.com/thien94/orb_slam3_ros) implementation. 

To launch the application:

```bash
roslaunch orb_slam3_ros <launch_file> \
    do_bag:=<do_bag> bag:=<bag> \
    do_save_traj:=<do_save_traj> \
    traj_file_name:=<traj_file_name> \
    do_lc:=<enable_loop_closing>
```

#### Parameters:

- `launch_file`: Specifies the launch file to use. Choices include:
    - `rover_mono_d435i.launch`
    - `rover_mono_pi-cam-02.launch`
    - `rover_mono_t265.launch`
    - `rover_mono-inertial_d435i_external.launch`
    - `rover_mono-inertial_d435i_internal.launch`
    - `rover_mono-inertial_pi-cam-02_external.launch`
    - `rover_mono-inertial_t265_external.launch`
    - `rover_mono-inertial_t265_internal.launch`
    - `rover_stereo_t265.launch`
    - `rover_stereo-inertial_t265_external.launch`
    - `rover_stereo-inertial_t265_internal.launch`
    - `rover_rgbd_d435i.launch`
    - `rover_rgbd-inertial_d435i_external.launch`
    - `rover_rgbd-inertial_d435i_internal.launch`

- `do_bag`: *(Optional)* Specifies whether to replay a bag. Set to either:
    - `true`: To replay a bag.
    - `false`: To not replay a bag.

- `bag`: *(Optional)* Specifies the path to the rosbag file.

- `do_save_traj`: *(Optional)* Specifies whether to save a predicted trajectory. Set to either:
    - `true`: To save the trajectory.
    - `false`: To not save the trajectory.

- `traj_file_name`: *(Optional)* Specifies the file path where the estimated trajectory should be saved.

- `do_lc`: *(Optional)* Specifies whether to enable loop closing. Set to either:
    - `true`: To enable loop closing.
    - `false`: To disable loop closing.
 
</details>

## Utilities

<details><summary>HuggingFace Download Script</summary>

`download.py` is a Python script to download chunked zip-files from HuggingFace.

### Command Syntax

```bash
python3 download.py \
    --locations <locations> \
    --scenarios <scenarios> \
    --save-dir <save-dir> \
    [--keep-parts]
```

#### Parameters:

- `locations`: Dataset locations to download; one or more of (`campus_small`, `campus_large`, `garden_small`, `garden_large`, `park`). Default is all locations.
- `scenarios`: Scenarios to download; one or more of (`summer`, `autumn`, `winter`, `spring`, `day`, `dusk`, `night`, `night-light`). Default is all scenarios.
- `save-dir`: Path to the directory in which to save files (default: current directory).
- `keep-parts`: If set, retain chunked part files after successful reconstruction.

</details>

<details><summary>Convert Raw Dataset to Rosbag</summary>

`raw_to_rosbag.py` is a Python script designed to convert raw sensor data into a ROS bag file. This tool is useful for working with robotics datasets, enabling streamlined integration with ROS-based tools and workflows.

The script supports various sensors and offers customization options through command-line arguments.

### Command Syntax

```bash
python3 raw_to_rosbag.py \
    --input_directory <input_directory> \
    --output_bag <output_bag> \
    --sensors <sensor_list> 
```

#### Parameters:

- `input_directory`: Path to the directory containing raw sensor data.
- `output_bag`: Path to the output ROS bag file. Defaults to `<input_directory>/rosbag.bag`.
- `sensors`: List of sensors to include in the ROS bag. Choices are: `d435i`, `t265`, `pi_cam`, and `vn100`.

</details>

<details><summary>Evaluation</summary>

`rover_eval` (located in [`evaluation/`](evaluation/)) is a lightweight Python utility library and CLI built on the [`evo`](https://github.com/michaelgrupp/evo) Python API for evaluating generated SLAM trajectories on the ROVER dataset.

Because the ROVER total-station ground truth provides 3D positions without orientation (measured at the tracking prism aligned with the UGV's rotation axis), `rover_eval`:
- Transforms estimated camera-frame trajectories to the UGV's rotation axis using the ROVER extrinsic calibrations (`d435i`, `t265`, `pi_cam_02`), compensating for the lever-arm offset of the front-mounted cameras (e.g., when the UGV rotates in place and the cameras trace a circle around the rotation axis).
- Uses `PoseRelation.point_distance` for both APE and RPE.
- Automatically selects **Sim(3)** alignment for monocular visual-only runs (`mono`) and **SE(3)** alignment for metric modalities (`mono-inertial`, `stereo`, `stereo-inertial`, `rgbd`, `rgbd-inertial`).
- Supports all benchmarked SLAM methods: `orb_slam3`, `open_vins`, `droid_slam`, `dpv_slam`, `vins_fusion`, and `svo_pro`.

### Installation

```bash
pip install ./evaluation
# With plotting support:
pip install "./evaluation[plot]"
```

### CLI Command Syntax

```bash
rover-eval \
    --gt <ground_truth_path> \
    --est <trajectory_path> [<trajectory_path_2> ...] \
    --algorithm <algorithm> \
    --modality <modality> \
    --camera <camera> \
    [--rpe] \
    [--plot <plot_path>] \
    [--output-json <output_json>]
```

#### Parameters:

- `gt`: Path to the ground-truth trajectory file (TUM, position-only `t x y z`, or EuRoC CSV).
- `est`: Path(s) to estimated SLAM trajectory file(s). Passing multiple files aggregates mean/std RMSE and tracking success across trials.
- `algorithm`: *(Optional)* SLAM algorithm (`orb_slam3`, `open_vins`, `droid_slam`, `dpv_slam`, `vins_fusion`, `svo_pro`).
- `modality`: *(Optional)* Sensor modality (`mono`, `mono-inertial`, `stereo`, `stereo-inertial`, `rgbd`, `rgbd-inertial`).
- `camera`: Camera sensor used to transform the camera trajectory to the UGV rotation axis (`d435i`, `t265`, `pi_cam_02`). Use `--no-calibration` if the trajectory is already transformed.
- `rpe`: *(Optional)* Also compute Relative Pose Error (default: 1 m delta, all pairs).
- `plot`: *(Optional)* Save a 2D XY trajectory plot colored by APE (single trajectory only).
- `output-json`: *(Optional)* Write the evaluation summary to a JSON file.

### Python API Example

```python
from rover_eval import evaluate_trajectory, evaluate_trials

res = evaluate_trajectory(
    gt="/path/to/groundtruth.txt",
    est="/path/to/slam_trajectory.txt",
    algorithm="droid-slam",
    modality="mono",
    camera="d435i",
    compute_rpe=True,
)
print(f"APE RMSE: {res.ape_rmse:.4f} m | RPE RMSE: {res.rpe_rmse:.4f} m")
```

For more options and multi-trial examples, see [`evaluation/README.md`](evaluation/README.md).

</details>

## Citing
If you find our work useful, please consider citing:
```bibtex
@ARTICLE{schmidt2025rover,
  author={Schmidt, Fabian and Daubermann, Julian and Mitschke, Marcel and Blessing, Constantin and Meyer, Stephan and Enzweiler, Markus and Valada, Abhinav},
  journal={IEEE Transactions on Robotics}, 
  title={ROVER: A Multiseason Dataset for Visual SLAM}, 
  year={2025},
  volume={41},
  number={},
  pages={4005-4022},
  keywords={Simultaneous localization and mapping;Visualization;Forestry;Robots;Lighting;Global navigation satellite system;Benchmark testing;Location awareness;Automobiles;Hands;Benchmark;datasets;simultaneous localization and mapping (SLAM);visual SLAM},
  doi={10.1109/TRO.2025.3577026}}

```
or our VI-SLAM Analysis
```bibtex
@article{schmidt2025visual,
  title={Visual-Inertial SLAM for Unstructured Outdoor Environments: Benchmarking the Benefits and Computational Costs of Loop Closing},
  author={Schmidt, Fabian and Blessing, Constantin and Enzweiler, Markus and Valada, Abhinav},
  journal={Journal of Field Robotics},
  year={2025},
  volume={42},
  number={7},
  pages={3726-3747},
  doi={10.1002/rob.22581},
  publisher={Wiley Online Library}
}
```
