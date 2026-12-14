# 6-DOF Rocket Powered Landing with Successive Convexification

> Private development repository. Public release is paused until the owner has reviewed the repository manually.

This MATLAB project studies free-final-time six-degree-of-freedom powered landing using successive convexification. Two entry scripts provide the static and adaptive trust-region workflows. Both use the same three-dimensional example configuration and can be adapted by changing the state and control dimensions consistently throughout the model.

## Landing animation

The clip below shows the vehicle attitude, descent path, target, and selected telemetry from the supplied landing run.

<video controls width="100%" poster="media/landing_animation_preview.png">
  <source src="media/landing_animation.mp4" type="video/mp4">
  Your browser does not support inline video. [Open the MP4](media/landing_animation.mp4).
</video>

[View or download the full-resolution MP4](media/landing_animation.mp4). The animation is approximately 18 seconds at 1080p and 30 frames per second. It was supplied from the AERO 6360 final-project working folder; the exact solver settings for the rendered run have not yet been confirmed.

## Contents

- [`run_static_trust_region.m`](run_static_trust_region.m): successive convexification with a fixed trust-region strategy.
- [`run_adaptive_trust_region.m`](run_adaptive_trust_region.m): successive convexification with adaptive trust-region updates.
- `dynamics/`, `optimization/`, `checks/`, and `plotting/`: MATLAB implementation and diagnostics.
- [`plotting/generate_landing_animation.m`](plotting/generate_landing_animation.m): creates a video from the `rocket` result struct left in the workspace by either entry script.
- [`plotting/check_landing_animation.m`](plotting/check_landing_animation.m): interactive preview and sampled frame export.
- `report.pdf`: submitted course report; retained in this private repository pending review.

## Requirements and use

Use MATLAB, CVX, and a solver supported by your CVX installation. Solver licensing is separate from the project. Add the repository folders (`dynamics`, `optimization`, `plotting`, and `checks`) to the MATLAB path or run an entry script from the repository root. Each script runs an optimization; inspect its settings before starting.

After running an entry script, the resulting `rocket` struct is available for animation:

```matlab
generate_landing_animation(rocket, filename="media/landing_animation.mp4");
check_landing_animation(rocket);
```

The visualization includes an original procedural rocket model. The supplied MP4 was rendered using a Saturn V model from the [CGTrader listing “Saturn V rocket LOW POLY”](https://www.cgtrader.com/items/891692/download-page). Before public release, verify the creator’s preferred name and the license and credit wording from the download record. The third-party model is not included in this repository and its terms are separate from any future license for project code.

## Citation and release status

See [`CITATION.cff`](CITATION.cff) for provisional citation metadata. Finalize the version and citation with a reviewed release. No DOI or open-source code license has been selected. All rights remain reserved while ownership, course-sharing permissions, and asset attribution are reviewed.

This repository remains private pending manual owner review. A public release also requires course-sharing approval, third-party rights review, dependency verification, and clean-clone reproduction.
