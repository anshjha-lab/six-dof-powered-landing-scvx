# 6-DOF Rocket Powered Landing with Successive Convexification

> Private development repository. This project is being prepared for a possible public release; media, third-party asset terms, citation metadata, and reuse terms are still under review.

This project studies free-final-time six-degree-of-freedom rocket powered landing using successive convexification. Four MATLAB entry scripts select in-plane or out-of-plane cases with static or adaptive trust-region workflows.

## Planned overview

The final README will lead with a short landing animation, then compare representative in-plane and out-of-plane trajectories and selected state/control histories. Each visual will identify the scenario and solver run, include a caption and alt text, and be generated from documented scripts where possible. A compact GIF preview will appear inline; larger MP4 files will be linked from a tagged release.

## Contents

- `runInPlane.m`, `runOutPlane.m`: static trust-region entry points.
- `runInPlane_AdaptiveTrust.m`, `runOutPlane_AdaptiveTrust.m`: adaptive trust-region entry points.
- `dynamics/`, `optimization/`, `checks/`, and `plotting/`: MATLAB implementation and diagnostics.
- `report.pdf`: submitted course report; included for private development and not yet reviewed for public release.

## Requirements and setup

MATLAB, CVX, and a supported solver configured for CVX. Solver licensing is separate from this project's terms. Review each entry script's settings before running; no long optimization is launched automatically.

The optional 3D rocket visualization expects a locally prepared `saturnVModel.mat` alongside the plotting code. The original third-party model is not packaged in this starter snapshot. Numerical examples should remain usable without that asset.

## Third-party model attribution

The Saturn V asset was obtained from the [CGTrader listing “Saturn V rocket LOW POLY”](https://www.cgtrader.com/items/891692/download-page). Before any public release, confirm the creator's preferred name and exact license/credit terms from the download record. If the terms do not permit redistribution, retain an original procedural visualization or omit the third-party model. Any permitted third-party asset and notice will remain separate from the license for original code.

## Citation and release status

See [`CITATION.cff`](CITATION.cff) for provisional software citation metadata. Finalize the version and citation with the first reviewed release. No DOI is assigned yet. No open-source license has been selected; all rights remain reserved while ownership, asset terms, and course-sharing permissions are reviewed.

## Media checklist

- [ ] 10–30 second MP4 showing landing, target, and vehicle attitude; identify scenario and solver run.
- [ ] MATLAB script or steps used to generate the animation.
- [ ] Optional compact GIF preview for the README.
- [ ] Representative in-plane/out-of-plane comparison and selected state/control plots.

This repository is not ready for public release. Course-sharing approval, third-party rights review, media, dependency details, and clean-clone reproduction remain to be completed.
