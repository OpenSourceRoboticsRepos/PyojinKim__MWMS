# CLAUDE.md

## What this is
MATLAB implementation of **MWMS (Manhattan World Max Stabbing)**: "Quasi-Globally Optimal and
Real-Time Visual Compass in Manhattan Structured Environments" (P. Kim, H. Li, K. Joo, RA-L 2022 /
ICRA 2022, DOI 10.1109/LRA.2022.3141751). It estimates drift-free 3-DoF camera orientation with
respect to the Manhattan frame (MF) from RGB-D images:
1. vertical dominant direction (VDD, 2-DoF) = dominant plane normal from depth (RANSAC on the
   point cloud for initialisation, then mean-shift tracking of surface normals in a cone);
2. remaining 1-DoF found by **Mine-and-Stab**: every LSD line whose great-circle normal can be
   orthogonal to a horizontal MF axis gives an interval of the rotation angle theta about the VDD;
   interval max stabbing returns the theta covered by the most intervals (quasi-global optimum in
   terms of inlier lines);
3. refinement of theta by Levenberg-Marquardt (`lsqnonlin`) on the orthogonal distance of line
   endpoints to the lines through the projected vanishing points.

## Layout
- `MWMS_core/main_script_ICL_NUIM.m` - main script (ICL-NUIM `of_kt0`, 100 frames,
  figures on, saves `[SaveDir '/MWMS.mat']` where `SaveDir` is never defined).
- `MWMS_core/setupParams_ICL_NUIM.m` (dataset path/frames), `load_param_MWMS.m` (parameters).
- `seekManhattanWorld.m` (first frame) / `trackManhattanWorld.m` (following frames):
  plane normal -> lines -> `ManhattanMaxStabbingIntervals.m` -> `clusterManhattanMaxStabbingLines.m`
  -> `refineOrthogonalParallelLines.m`.
- `MWMS_core/Interval_Stabbing/` - theta interval computation and `maxStabbing.m`.
- `computeConsistencyMeasure1/2.m`, `computeRotationMatrixDifference.m` - CM1 [deg], CM2 [px],
  RMD [deg] metrics against ground truth.
- `MWMS_core/addon/lsd_1.6/` - LSD line detector (C) + MATLAB wrapper; only a Windows MEX shipped.
- `ICL-NUIMdataset/of_kt0/` - 100 bundled RGB-D frames (TUM format) + ground truth (66 MB).

## MATLAB dependencies (not in Octave)
`estimateSurfaceNormalGradient_mex` (Windows MEX only; `estimateSurfaceNormalGradient.m` is the
source), `MEX_lsd_cmd` (Windows MEX), `optimoptions`/`lsqnonlin` (Optimization Toolbox),
`vrrotvec2mat` (Simulink 3D), `integralImage` (IPT), `dcm2angle` (Aerospace).

## Docker (OSRR replication)
GNU Octave 9.4 (`gnuoctave/octave:9.4.0`) + Forge `image`, `optim` (with `struct`, `statistics` 1.6.7); no MATLAB.
- `Dockerfile` - installs the Octave packages, builds the LSD MEX from `addon/lsd_1.6` sources,
  runs as non-root user `mwms`.
- `docker/octave_shims/` - `optimoptions` (-> optimset), `vrrotvec2mat` (Rodrigues),
  `integralImage`, `dcm2angle`, `estimateSurfaceNormalGradient_mex` (-> the `.m` version).
- `docker/octave/run_mwms_demo.m` - headless driver following `main_script_ICL_NUIM.m`
  (no figures), prints per-frame rotation error and CM1/CM2/RMD, writes results to `MWMS_OUT`.
- `docker/run_demo.sh` - default CMD; env `MWMS_FRAMES`, `MWMS_RMD_THRESHOLD`, `MWMS_DATA`,
  `MWMS_OUT`; prints `[demo] RESULT: PASS|FAIL`.

```
docker build --progress=plain -t osrr/pyojinkim__mwms:demo .
docker run --rm --cpus=3 --name osrr_mwms osrr/pyojinkim__mwms:demo
```
