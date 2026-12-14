# 6-DOF Rocket Powered Landing with Successive Convexification

Solve free-final-time powered landing with a six-degree-of-freedom rigid-body model and successive convexification. Two entry scripts provide fixed and adaptive trust-region strategies.

![Animated powered landing with vehicle attitude, descent path, and control telemetry](media/landing_animation.gif)

*Reference landing animation with vehicle attitude, trajectory, target, and telemetry.* [Technical report](report.pdf)

## Quick start

Use MATLAB with CVX and a conic solver supported by your CVX installation. Run `cvx_setup` after installing CVX and select an available solver. Open MATLAB in the repository root and run one workflow:

```matlab
run_static_trust_region
% or
run_adaptive_trust_region
```

Each entry script configures the example, solves the trajectory, checks nonlinear propagation, and creates state/control plots and a visualization. No optimization is run when the repository is opened.

The example uses a wet mass of 30,000 kg, dry mass of 22,000 kg, maximum thrust of 800 kN, minimum throttle of 40%, and 50 discretization nodes. Position and velocity are expressed in an Up-East-North inertial frame. The initial position is [200, 150, 150] m and the initial velocity is [−50, 40, 10] m/s.

## Repository structure

| Path | Purpose |
| --- | --- |
| `run_static_trust_region.m` | Example setup, fixed trust-region workflow, and plots |
| `run_adaptive_trust_region.m` | Example setup, adaptive trust-region workflow, and plots |
| `optimization/` | Convex subproblems, discretization, iteration, and trust updates |
| `dynamics/` | Nonlinear equations, analytical Jacobians, and attitude utilities |
| `checks/` | Model, Jacobian, integration, and solution diagnostics |
| `plotting/` | Vehicle visualization, animation rendering, and frame checks |
| `media/` | README GIF |
| `report.pdf` | Derivation and discussion of the method |
| `CITATION.cff` | Software citation metadata |

## Change the example

Edit the configuration blocks at the top of either entry script. Keep the two scripts' physical settings aligned when comparing the trust-region strategies.

| What to change | Settings or source |
| --- | --- |
| Mass, thrust, and propulsion | `wetMass_kg`, `dryMass_kg`, `maxThrust_N`, `minThrottle`, `Isp_s` |
| Nondimensionalization | `DU` (m), `MU` (kg), `TU` (s); update dimensional conversions consistently |
| Gravity, inertia, thrust offset | `problem.N_g`, `problem.J_B`, `problem.r_T` |
| Initial and terminal states | `problem.N_r_0/N_r_f`, `N_v_0/N_v_f`, `q_BN_0/q_BN_f`, `B_omega_0/B_omega_f` |
| Pointing and path limits | `problem.delta_max`, `theta_max`, `gamma_gs`, `omega_max` |
| Mesh, tolerances, penalties | `optimization.nodes`, `max_iter`, tolerances, and weights |
| Adaptive trust strategy | `trustMode`, scalar/componentwise radii, `rho0/rho1/rho2`, `alpha`, and `beta` |

The default model always uses a 14-element state `[mass; position(3); velocity(3); quaternion(4); angular-rate(3)]` and a three-component body-frame thrust control. Quaternions are scalar first. Planar examples can be represented within this model using appropriate boundary conditions. A change to the state dimension requires matching changes in the dynamics, Jacobians, both optimizers, checks, and plots.

To change the equations, start with `dynamics/landingDynamics.m` and `dynamics/dynamicsJacobians.m`. To change the objective, constraints, discretization, or acceptance rules, edit `optimization/runSCvx.m` or `optimization/runSCvx_AdaptiveTrust.m`. Both files contain their convex subproblem implementations as local functions.

## Check a solution

The entry scripts call `checkNonlinear` after solving. Inspect the reported propagation errors and constraint margins as well as the solver's convergence output; reaching the iteration limit alone is not evidence of convergence.

The model/Jacobian check can be run without solving an optimization:

```matlab
run("checks/checkModel.m")
```

The separate `checks/checkSTMIntegration.m` script compares integration approaches with a dense example grid.

## Render and customize media

A solved entry script leaves a `rocket` struct in the workspace. Export a video or sample frames with:

```matlab
generate_landing_animation(rocket, filename="outputs/landing_animation.mp4");
check_landing_animation(rocket);
```

Edit the plotting sections of the entry scripts for diagnostic figures. Edit `plotting/generate_landing_animation.m` for video layout, frame rate, or playback speed, and `plotting/rocket3dModel.m` for vehicle appearance. The renderer uses a procedural rocket by default. To use your own OBJ/STL model, follow [the Blender conversion guide](plotting/README.md). An optional converted mesh is loaded automatically when available.

The README uses a compact GIF for inline display. See [plotting/README.md](plotting/README.md) for the FFmpeg conversion command. High-resolution video exports are generated locally and ignored by Git.

The reference animation illustrates a supplied trajectory; its original solver settings are not archived. Re-rendering with the current example produces a new result and uses the procedural vehicle rather than the reference clip's Saturn V mesh.

## Attribution and citation

The Saturn V mesh visible in the reference GIF came from the [CGTrader listing “Saturn V rocket LOW POLY”](https://www.cgtrader.com/items/891692/download-page). Its creator credit and license terms must be taken from the original download record; no creator name or redistribution permission is asserted here. The mesh itself is not distributed.

Use [CITATION.cff](CITATION.cff) to cite the software. No DOI has been assigned. See [COPYRIGHT.md](COPYRIGHT.md) for reuse terms; dependencies and third-party assets retain their own terms.
