# VINS-Fusion: initialization (mono + IMU) and my threshold change

Status: draft. Sections marked TODO need your own run data.

## 1. Why initialization is hard

A single camera measures only the **direction** to each feature (a bearing). After the first few frames these are still unknown:

- the metric **scale** `s`
- the **gravity** direction
- the **velocity** and the IMU **biases**

The IMU gives metric acceleration and rotation rate, but it is biased and its integral drifts. So VINS initializes in three stages:

1. Vision-only structure from motion (SfM) over the sliding window, correct only up to scale.
2. Align that structure with the IMU preintegration, to recover gyro bias, velocity, gravity and scale.
3. Start the sliding-window optimizer.

**Observability:** scale only becomes observable with translation *and* acceleration. Constant velocity, or pure rotation, leaves it undetermined. This is why `vio_drive.sh` alternates between 0.5 and 0.1 m/s.

## 2. Stage 1 in the code: `Estimator::relativePose()`

File: `vins/src/estimator/estimator.cpp`. It looks through the window for a frame `l` that can be paired with the newest frame. A frame is accepted when all three hold:

- the number of correspondences is above a threshold (**was 20, I set 12**)
- average parallax x 460 is above 30 pixels
- `solveRelativeRT()` succeeds (epipolar geometry, below)

### Epipolar geometry (derivation)

Let a 3D point be `P1` in camera 1 and `P2 = R P1 + t` in camera 2. Take the cross product with `t`:

```
t x P2 = t x (R P1)        (because t x t = 0)
```

`P2` is perpendicular to `t x P2`, so its dot product with it is zero:

```
P2 . (t x R P1) = 0   ->   P2^T [t]x R P1 = 0
```

Dividing by the depths gives the constraint on normalized image points `x1`, `x2`:

```
x2^T E x1 = 0,    E = [t]x R
```

- `E` has 5 degrees of freedom (3 for `R`, 2 for the direction of `t`). The minimum is 5 points (5-point algorithm), or 8 for the linear version.
- `t` is only known **up to scale**. A monocular camera cannot see metric size.
- RANSAC removes wrong matches. `E` is decomposed into 4 candidate `(R, t)` pairs, and the one that puts the points in front of both cameras wins (cheirality check).

**Degeneracy:** with pure rotation, `t = 0`, so `E = 0` and nothing can be estimated. The parallax caused by rotation does not depend on depth. That is why the average parallax test exists.

### The "30 pixels" gate

Parallax is measured on the normalized plane, then multiplied by a **hard-coded 460**, which stands for a focal length in pixels. The gate is only a real 30 pixels if your `fx` is about 460.

TODO: open `config/go2_cam0_pinhole.yaml`, write your `fx` here, and say how far it is from 460.

## 3. What my change does (20 -> 12)

```diff
-        if (corres.size() > 20)
+        if (corres.size() > 12)
```

**Why I made it (hypothesis):** the simulated Gazebo world has low texture, so the feature tracker may only hold a few dozen matches. With a threshold of 20, initialization may never start.

**What it costs:**

- Fewer correspondences give a noisier `E`, so worse `(R, t)`, worse SfM, and worse scale and gravity estimates.
- In the upstream code I know, `solveRelativeRT()` also requires RANSAC inliers `> 12`. If so, with exactly 13 correspondences all 13 must be inliers, so the real gate is higher than 12.

Verify in your copy:

```bash
grep -n "inlier_cnt" ros2_ws/src/VINS-Fusion-ROS2/vins/src/initial/solve_5pts.cpp
```

## 4. Stage 2 and 3, briefly

- **Global SfM:** triangulate features, estimate other frames with PnP, refine with bundle adjustment (Ceres). Still up to scale.
- **Visual-inertial alignment:**
  1. Gyro bias: minimize the mismatch between camera-derived relative rotations and IMU-preintegrated ones (linear least squares in the bias).
  2. Solve a linear system for velocities, gravity and scale `s` from the position and velocity preintegration terms.
  3. Refine gravity on its tangent space, with its length fixed at `g_norm` (9.81007 in my config).
- Then the sliding-window optimizer takes over: IMU preintegration residuals plus camera reprojection residuals, solved by Gauss-Newton or Levenberg-Marquardt.

## 5. Where this shows up in my project

- `go2_sim_config.yaml`: `body_T_cam0` (camera is 0.38 m ahead and 0.06 m above the IMU, with a rotation between the robot and camera axes), `estimate_extrinsic: 1`, `estimate_td: 1`, and the IMU noise values `acc_n`, `gyr_n`, `acc_w`, `gyr_w`.
- `vio_drive.sh`: the speed changes give the IMU acceleration for scale.
- The divergence of VINS in my runs.

**Divergence hypotheses (to test, not conclusions):**

1. A weak initial SfM, because of few correspondences.
2. A wrong initial `body_T_cam0`, or IMU noise values that do not match the simulated IMU.
3. Too little excitation in a 20 s run.
4. Camera-IMU timestamps in the simulation.

## 6. Experiment to turn hypotheses into findings

TODO: for each setting, run the same `vio_drive.sh` 3 times (restart VINS every time) and fill in:

| Threshold | Runs that initialized | Time to initialize (s) | APE RMSE (m) |
|---|---|---|---|
| 20 | | | |
| 15 | | | |
| 12 | | | |

## 7. Interview questions

**Why can't a monocular VIO start from standstill?**
Scale and gravity are unobservable without translation and acceleration. A pure rotation gives no depth information.

**What does the essential matrix constraint say?**
Corresponding points satisfy `x2^T [t]x R x1 = 0`. It has 5 degrees of freedom and gives `t` only up to scale.

**Why did you lower the correspondence threshold, and what is the risk?**
The simulated scene gave few tracked features, so initialization never started. The risk is a noisier relative pose, which gives a poorer scale and gravity estimate and can make the later optimization diverge.

**Why does your motion script change speed?**
Acceleration is what makes the metric scale observable. Constant velocity does not.

**What is `body_T_cam0` and what happens if it is wrong?**
It is the camera pose in the IMU (body) frame. A wrong value makes vision and IMU disagree, which VINS can partly correct with `estimate_extrinsic`, but only if the initial guess is close.
