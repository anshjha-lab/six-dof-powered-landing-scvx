%CHECKSTMINTEGRATION Compare two different ODE propagations.
clc; clear; close all;

projectFolder = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projectFolder, 'dynamics'));

DU = 9.81;
MU = 10000;

problem.N_g = [-9.81; 0; 0] /DU; % Body gravity vector
problem.alpha_mdot = 1/(282*9.81) *DU; % 1/(Isp*g0)
problem.J_B = diag([100000, 4000000, 4000000]/(MU*DU^2));
problem.r_T = [-14;0;0] /DU;
problem.m_wet = 30000 /MU;
problem.m_dry = 22000 /MU;
problem.T_max = 800000 /(MU*DU);
problem.T_min = problem.T_max*0.3;

problem.N_r_0 = [1000;200;0] /DU;
problem.N_v_0 = [-50;0;0]  /DU; % Example initial velocity in the Up-East-North frame

problem.N_r_f = [0;0;0]; % Fixed
problem.N_v_f = [0;0;0] /DU; % Fixed
problem.q_BN_0 = [1; 0; 0; 0];
problem.q_BN_f = [1; 0; 0; 0]; % Fixed
problem.B_omega_0 = [0;0;0]; % Fixed
problem.B_omega_f = [0;0;0]; % Fixed
problem.tof_guess = 20; % Initial flight-time estimate

nodes = 5000;
K = 0:1:nodes-1;

% ------ Initialization of problem ---------
alpha1 = (nodes - K)/(nodes);
alpha2 = K/(nodes);

m_k = alpha1*problem.m_wet + alpha2*problem.m_dry;
N_r_k = alpha1.*problem.N_r_0 + alpha2.*problem.N_r_f;
N_v_k = alpha1.*problem.N_v_0 + alpha2.*problem.N_v_f;
q_BN_k = repmat([1; 0;0;0],1, nodes);
B_omega_k = repmat(zeros(3,1),1,nodes);

X_ref = [m_k; N_r_k; N_v_k; q_BN_k; B_omega_k];
U_ref = -m_k .* problem.N_g;

% Some random control inputs for attitude dynamics to kick in
U_ref(2,24) = 2.0;
U_ref(3,25) = 1.0;
U_ref(2,26) = -2.8;

intervals = [1:nodes/10:nodes-1, nodes-1];
odeOptions = odeset('RelTol', 1e-13, 'AbsTol', 1e-14);
names = {'x end', 'A bar', 'B bar', 'C bar', 'Sigma bar', 'z bar'};
worstError = 0;

tau = K/(nodes-1);

for k = intervals
    t0 = tau(k);
    t1 = tau(k+1);
    x0 = X_ref(:,k);
    u0 = U_ref(:,k);
    u1 = U_ref(:,k+1);

    STM = eye(14); STM_B = zeros(14,3); STM_C = zeros(14,3); STM_Sigma = zeros(14,1); STM_z = zeros(14,1);
    STM = STM(:); STM_B = STM_B(:); STM_C = STM_C(:); STM_Sigma = STM_Sigma(:); STM_z = STM_z(:);

    y0 = [X_ref(:,k); STM; STM_B; STM_C; STM_Sigma; STM_z];

    [~, forwardHistory] = ode45(@(t,y) intervalODE(t,y,t0,t1,u0,u1,problem,false), ...
        [t0,t1], y0, odeOptions);
    [~, inverseHistory] = ode45(@(t,y) intervalODE(t,y,t0,t1,u0,u1,problem,true), ...
        [t0,t1], y0, odeOptions);

    forward = unpack(forwardHistory(end,:), false, nodes);
    inverse = unpack(inverseHistory(end,:), true, nodes);
    fprintf('\nInterval %d:\n', k);
    for j = 1:numel(names)
        left = forward{j};
        right = inverse{j};
        error = max(abs(left(:) - right(:)));
        fprintf('  %-10s max absolute difference: %.3e\n', names{j}, error);
        worstError = max(worstError, error);
    end
end

fprintf('\nLargest difference over all checked intervals: %.3e\n', worstError);
assert(worstError < 1e-7, 'The two integration methods disagree.');
fprintf('STM integration comparison passed.\n');

function dy = intervalODE(t,y,t0,t1,u0,u1,problem,useInverse)
    alpha = (t1-t)/(t1-t0);
    beta = (t-t0)/(t1-t0);
    u = alpha*u0 + beta*u1;

    x = y(1:14);
    STM = reshape(y(15:14+14*14),14,14);
    STM_B = reshape(y(14*15+1 : 14*18),14,3);
    STM_C = reshape(y(14*18+1 : 14*21),14,3);
    STM_Sigma = reshape(y(14*21+1 : 14*22),14,1);
    STM_z = reshape(y(14*22+1 : 14*23),14,1);

    f = landingDynamics(x,u,problem);
    [A,B] = dynamicsJacobians(x,u,problem);
    sigma = problem.tof_guess;
    A_tau = sigma*A; B_tau = sigma*B;
    z = -A_tau*x-B_tau*u;
    dx = sigma*f;
    dPhi = A_tau*STM;

    if useInverse
        % Integrate Phi(t,t0)^(-1) times integrand. Phi(t1,t0) is applied
        % outside when using B_bar, C_bar, Sigma_bar and z_bar,
        dPhi_B = STM\(B_tau*alpha);
        dPhi_C = STM\(B_tau*beta);
        dPhi_Sigma = STM\f;
        dPhi_z = STM\z;
    else
        % My method: the same integral with its STM included.
        dPhi_B = B_tau*alpha + A_tau*STM_B;
        dPhi_C = B_tau*beta + A_tau*STM_C;
        dPhi_Sigma = landingDynamics(x, u, problem) + A_tau*STM_Sigma;
        dPhi_z = -A_tau*x - B_tau*u  + A_tau*STM_z;
    end
    dy = [dx; dPhi(:); dPhi_B(:); dPhi_C(:); dPhi_Sigma(:); dPhi_z(:)];
end

function parts = unpack(history,useInverse, nodes)
    for k = 1:(nodes-1)
        X_hat_end(k,:) = history(end,1:14);
        A_bar(:,:,k) = reshape(history(end,15:14+14*14),14,14);
        B_bar(:,:,k) = reshape(history(end,14*15+1:14*18),14,3);
        C_bar(:,:,k) = reshape(history(end,14*18+1:14*21),14,3);
        Sigma_bar(:,:,k) = reshape(history(end,14*21+1:14*22),14,1);
        z_bar(:,:,k) = reshape(history(end,14*22+1:14*23),14,1);

        if useInverse
            B_bar(:,:,k) = A_bar(:,:,k) *B_bar(:,:,k);
            C_bar(:,:,k) = A_bar(:,:,k) *C_bar(:,:,k);
            Sigma_bar(:,:,k) = A_bar(:,:,k) * Sigma_bar(:,:,k);
            z_bar(:,:,k) = A_bar(:,:,k) *z_bar(:,:,k);
        end
    end
    parts = {X_hat_end, A_bar, B_bar, C_bar, Sigma_bar, z_bar};
end
