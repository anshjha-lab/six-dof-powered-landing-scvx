% CHECKMODEL Check the nonlinear dynamics and their analytic Jacobians.
% These are test values.

projectFolder = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projectFolder, 'dynamics'));

problem.N_g = [-1; 0; 0];
problem.r_T = [-0.01; 0; 0];
problem.J_B = diag([0.01, 0.012, 0.014]);
problem.alpha_mdot = 0.1;

% Check 1: aligned thrust balances gravity and produces no torque.
xHover = [2; zeros(6,1); 1; zeros(6,1)];
uHover = [2; 0; 0];
fHover = landingDynamics(xHover, uHover, problem);
expectedHover = [-0.2; zeros(13,1)];
assert(isequal(size(fHover), [14,1]));
assert(max(abs(fHover - expectedHover)) < 1e-12, ...
    'Hover check failed. Inspect mass flow, gravity, and torque.');
fprintf('Hover check passed.\n');

% Check 2: a 90-degree attitude rotates body-X thrust toward inertial East.
xTurned = xHover;
xTurned(8:11) = [cos(pi/4); 0; 0; sin(pi/4)];
fTurned = landingDynamics(xTurned, uHover, problem);
assert(max(abs(fTurned(5:7) - [-1; 1; 0])) < 1e-12, ...
    'Attitude check failed. Inspect the DCM direction and transpose.');
fprintf('Attitude check passed.\n');

% Use a general state so the finite differences exercise all Jacobian blocks.
q = [0.95; 0.10; -0.20; 0.15];
q = q / norm(q);
x = [2; 4; 3; 0.5; -0.3; 0.2; 0.1; q; 0.2; -0.3; 0.4];
u = [2; 0.2; -0.1];
[A, B] = dynamicsJacobians(x, u, problem);
assert(isequal(size(A), [14,14]) && isequal(size(B), [14,3]), ...
    'Jacobian dimensions must be 14-by-14 and 14-by-3.');

% Central difference: perturb one state entry at a time.
% Perturb quaternion entries independently, No renormalization.
% The analytic Jacobian differentiates the DCM formula in R^4.
Afd = zeros(14,14);
for j = 1:14
    h = 1e-6 * max(1, abs(x(j)));
    xPlus = x;
    xMinus = x;
    xPlus(j) = xPlus(j) + h;
    xMinus(j) = xMinus(j) - h;
    Afd(:,j) = (landingDynamics(xPlus,u,problem) - ...
                landingDynamics(xMinus,u,problem)) / (2*h);
end

% Repeat the same for the three control entries.
Bfd = zeros(14,3);
for j = 1:3
    h = 1e-6 * max(1, abs(u(j)));
    uPlus = u;
    uMinus = u;
    uPlus(j) = uPlus(j) + h;
    uMinus(j) = uMinus(j) - h;
    Bfd(:,j) = (landingDynamics(x,uPlus,problem) - ...
                landingDynamics(x,uMinus,problem)) / (2*h);
end

[errorA, indexA] = max(abs(A(:) - Afd(:)));
[rowA, colA] = ind2sub(size(A), indexA);
[errorB, indexB] = max(abs(B(:) - Bfd(:)));
[rowB, colB] = ind2sub(size(B), indexB);
fprintf('A: max absolute error %.3e at row %d, column %d.\n', ...
    errorA, rowA, colA);
fprintf('B: max absolute error %.3e at row %d, column %d.\n', ...
    errorB, rowB, colB);

tolerance = 1e-6;
assert(errorA < tolerance && errorB < tolerance, ...
    'A Jacobian check failed. Inspect the reported row and column.');
fprintf('Jacobian checks passed.\n');
