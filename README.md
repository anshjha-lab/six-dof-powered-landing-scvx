# 6-DOF Rocket Powered Landing with Successive Convexification

> Private development repository. Public release is paused until the owner has reviewed it manually.

This MATLAB project solves a free-final-time, six-degree-of-freedom powered-landing problem using successive convexification. The two entry scripts select the optimization strategy: a fixed trust region or an adaptive trust region. The entry point names denote the optimization strategy; they do not encode a particular geometry configuration.

## Landing animation

The supplied clip shows vehicle attitude, descent path, target, and selected telemetry.

<video controls width="100%" poster="media/landing_animation_preview.png">
  <source src="media/landing_animation.mp4" type="video/mp4">
  Your browser does not support inline video. [Open the MP4](media/landing_animation.mp4).
</video>

[Open or download the MP4](media/landing_animation.mp4). It is about 18 seconds, 1080p, and 30 frames per second. It came from the AERO 6360 final-project folder. The exact solver settings and entry script that produced this particular clip have not been confirmed, so the supplied video should be treated as a reference result rather than a guaranteed output of the defaults below.

## Repository map

- `run_static_trust_region.m`: example problem setup, fixed trust-region solve, diagnostics, and plots.
- `run_adaptive_trust_region.m`: same example setup with adaptive trust-region solve, diagnostics, and plots.
- `optimization/runSCvx.m` and `optimization/runSCvx_AdaptiveTrust.m`: successive-convexification iteration and trust-region update logic.
- `dynamics/landingDynamics.m` and `dynamics/dynamicsJacobians.m`: continuous-time model and derivatives.
- `checks/`: nonlinear propagation and model consistency checks.
- `plotting/`: landing visualization functions and animation export.
- `media/`: supplied MP4 and a poster image for the README.
- `report.pdf`: submitted course report retained in this private repository.

## Requirements and run

Use MATLAB, CVX, and a solver supported by your CVX installation. Configure CVX and its solver once in MATLAB (for example, with `cvx_setup`). Solver licenses are handled separately from this repository.

Open MATLAB in the repository root, then run one workflow:

```matlab
run_static_trust_region
% or
run_adaptive_trust_region
```

Each script starts a full optimization, then runs nonlinear checks and creates plots. Inspect the settings before starting. The solved values remain in the MATLAB workspace, including the `rocket` struct used by the animation utilities.

To render or inspect a video from a solved workspace:

```matlab
generate_landing_animation(rocket, filename="media/landing_animation.mp4");
check_landing_animation(rocket);
```

The animation generator uses an original procedural rocket visualization and does not require the third-party model file. The checked-in MP4 itself was rendered with a Saturn V model from the [CGTrader listing “Saturn V rocket LOW POLY”](https://www.cgtrader.com/items/891692/download-page). Before public release, verify the creator’s preferred name and license/credit wording using the download record. The model is not included in this repository; its rights remain separate from any future code license.

## Change the example values

Both entry scripts contain parallel setup blocks near the top. Keep these blocks aligned when you want to compare the two trust-region strategies on the same problem.

- **Units and vehicle properties:** edit `DU`, `MU`, `TU`, `Isp_s`, `wetMass_kg`, `dryMass_kg`, `maxThrust_N`, and `minThrottle`.
- **Environment and constraints:** edit the `problem.*` assignments for gravity, thrust limits, pointing and glide-slope limits, inertia, and thrust offset.
- **Initial and terminal conditions:** edit `problem.N_r_0`, `problem.N_v_0`, `problem.q_BN_0`, `problem.B_omega_0` and their terminal counterparts. Update `problem.X0` and `problem.Xf` consistently.
- **Mesh and convergence:** edit `optimization.nodes`, `optimization.max_iter`, tolerances, and penalty weights.
- **Trust-region behavior:** in the adaptive entry script, edit `optimization.trustMode`, trust radii, and the `rho0/rho1/rho2/alpha/beta` acceptance/update parameters. The static workflow settings are passed to `runSCvx`; its convex subproblem and trust model are implemented in `optimization/runSCvx.m`.

The current dynamics use a 14-element state `[mass; position(3); velocity(3); quaternion(4); angular-rate(3)]` and a 3-element thrust control. No entry filename is tied to a particular planar case. To change the state or control dimension or alter the physical model, update the state packing and matching dimensions together in `dynamics/landingDynamics.m`, `dynamics/dynamicsJacobians.m`, both optimization implementations, the CVX subproblem code within the optimization files, the checks, and the plotting code. Changing only the initial-condition vectors is not enough.

## Figures and animation controls

The entry scripts contain the inline diagnostic plots after the solver call. Adjust those plot sections for labels, views, or displayed histories. Edit `plotting/generate_landing_animation.m` for video resolution, frame rate, playback speed, and telemetry layout; its output defaults to `media/landing_animation.mp4`. Edit `plotting/rocket3dModel.m` for the procedural vehicle appearance. `plotting/check_landing_animation.m` provides a preview and frame samples.

## Citation and release status

See [`CITATION.cff`](CITATION.cff) for provisional citation metadata. Finalize it with a reviewed release; no DOI or code license has been selected. All rights remain reserved while authorship, course-sharing approval, and third-party attribution are reviewed.

This repository remains private pending manual owner review. The animation’s exact solve provenance is still unknown, and CVX/solver setup and a clean-clone run still need to be checked before a public release.
