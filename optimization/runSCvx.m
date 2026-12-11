function [X_final, U_final, tof_final, X_hat_end, A_bar, B_bar, C_bar, Sigma_bar, z_bar] = ...
                                                runSCvx(problem, optimization)
%RUNSCVX Full code to run discretized and linearized optimization problem

    nodes = optimization.nodes;
    K = 0:1:nodes-1;

    % ------ Initialization of problem ---------
    alpha1 = (nodes - K)/(nodes);
    alpha2 = K/(nodes);

    m_k = alpha1*problem.m_wet + alpha2*problem.m_dry;
    N_r_k = alpha1.*problem.N_r_0 + alpha2.*problem.N_r_f;
    N_v_k = alpha1.*problem.N_v_0 + alpha2.*problem.N_v_f;
    q_BN_k = repmat([1; 0;0;0],1, nodes);
    B_omega_k = repmat(zeros(3,1),1,nodes);

    X_ref = [ m_k; N_r_k; N_v_k; q_BN_k; B_omega_k];
    U_ref = -m_k .* problem.N_g;
    sigma_ref = problem.tof_guess;

    % ------ Solve for A_bar to z_bar for iter 0 ---------

    tau = K/(nodes-1);

    X_hat_end = zeros(nodes-1, 14); % Reference nonlinear trajectory
    A_bar = zeros(14,14,nodes-1);
    B_bar = zeros(14,3,nodes-1);
    C_bar = zeros(14,3,nodes-1);
    Sigma_bar = zeros(14,1,nodes-1);
    z_bar = zeros(14,1,nodes-1);

    for k = 1:(nodes-1)
        t_now = tau(k); t_next = tau(k+1);
        U_now = U_ref(:,k); U_next = U_ref(:,k+1);
        STM = eye(14); STM_B = zeros(14,3); STM_C = zeros(14,3); STM_Sigma = zeros(14,1); STM_z = zeros(14,1);
        STM = STM(:); STM_B = STM_B(:); STM_C = STM_C(:); STM_Sigma = STM_Sigma(:); STM_z = STM_z(:);

        y0 = [X_ref(:,k); STM; STM_B; STM_C; STM_Sigma; STM_z];

        [~,history] = ode45(@(t,y) AugmentedDynamics(t,y,sigma_ref, t_now, t_next, U_now, U_next, problem), ...
            [t_now, t_next], y0);
        X_hat_end(k,:) = history(end,1:14);
        A_bar(:,:,k) = reshape(history(end,15:14+14*14),14,14);
        B_bar(:,:,k) = reshape(history(end,14*15+1:14*18),14,3);
        C_bar(:,:,k) = reshape(history(end,14*18+1:14*21),14,3);
        Sigma_bar(:,:,k) = reshape(history(end,14*21+1:14*22),14,1);
        z_bar(:,:,k) = reshape(history(end,14*22+1:14*23),14,1);
    end

    % ------ Successive Convexification Loop  ---------

    converged = false;
    for iter = 1:optimization.max_iter
        % Solve convex Discrete-Time Fixed-Final-Time Problem
        [X_update, U_update, sigma_update, Nu_vec, Del, Del_sigma] = ...
            solveSCvx(problem, X_ref, U_ref, sigma_ref, A_bar, B_bar, C_bar, Sigma_bar, z_bar, optimization);

        dX = X_update - X_ref;
        dU = U_update - U_ref;
        fprintf('dm %.2e  dr %.2e  dv %.2e  dq %.2e  dw %.2e  du %.2e\n', ...
            norm(dX(1,:)), norm(dX(2:4,:),'fro'), norm(dX(5:7,:),'fro'), ...
            norm(dX(8:11,:),'fro'), norm(dX(12:14,:),'fro'), norm(dU,'fro'));

        dX = full(X_update - X_ref);
        dU = full(U_update - U_ref);
        usedTrust = sum(dX.^2,1) + sum(dU.^2,1);
        trustSlack = full(Del) - usedTrust;

        [peakChange, peakNode] = max(vecnorm(dU,2,1));
        fprintf('iter %d: min trust slack %.2e, peak du %.3f at node %d\n', ...
            iter, min(trustSlack), peakChange, peakNode);

        % Update X_ref, U_ref, sigma_ref
        X_ref = X_update; U_ref = U_update; sigma_ref = sigma_update;

        fprintf('iter %2d: tof %.6f, Del %.3e, Del_tof %.3e, Nu %.3e\n', ...
            iter, sigma_update, norm(Del,2), norm(Del_sigma), norm(Nu_vec,1));

        if norm(Del) < optimization.Del_tol && norm(Nu_vec,1) < optimization.nu_tol
            converged = true;
            break
        else
            for k = 1:(nodes-1)
                t_now = tau(k); t_next = tau(k+1);
                U_now = U_ref(:,k); U_next = U_ref(:,k+1);
                STM = eye(14); STM_B = zeros(14,3); STM_C = zeros(14,3); STM_Sigma = zeros(14,1); STM_z = zeros(14,1);
                STM = STM(:); STM_B = STM_B(:); STM_C = STM_C(:); STM_Sigma = STM_Sigma(:); STM_z = STM_z(:);

                y0 = [X_ref(:,k); STM; STM_B; STM_C; STM_Sigma; STM_z];

                [~,history] = ode45(@(t,y) AugmentedDynamics(t,y,sigma_ref, t_now, t_next, U_now, U_next, problem), ...
                    [t_now, t_next], y0);
                X_hat_end(k,:) = history(end,1:14);
                A_bar(:,:,k) = reshape(history(end,15:14+14*14),14,14);
                B_bar(:,:,k) = reshape(history(end,14*15+1:14*18),14,3);
                C_bar(:,:,k) = reshape(history(end,14*18+1:14*21),14,3);
                Sigma_bar(:,:,k) = reshape(history(end,14*21+1:14*22),14,1);
                z_bar(:,:,k) = reshape(history(end,14*22+1:14*23),14,1);
            end
        end
    end

    if ~converged
        error('SCvx did not converge after %d iterations (trust %.3e, virtual control %.3e). No plots were generated.', ...
            optimization.max_iter, norm(Del,2), norm(Nu_vec,1));
    end

    X_final = X_ref;
    U_final = U_ref;
    tof_final = sigma_ref;

    % Check on Control
    minThrustMargin = Inf;
    minThrustInterval = 0;
    for k = 1:(nodes-1)
        u0 = full(U_final(:,k));
        direction = full(U_final(:,k+1)) - u0;
        directionSquared = direction.'*direction;
        if directionSquared > 0
            fraction = max(0, min(1, -(u0.'*direction)/directionSquared));
        else
            fraction = 0;
        end
        margin = norm(u0 + fraction*direction) - problem.T_min;
        if margin < minThrustMargin
            minThrustMargin = margin;
            minThrustInterval = k;
        end
    end
    fprintf('Minimum between-node thrust margin: %.3e (interval %d)\n', ...
        minThrustMargin, minThrustInterval);
end



function dy = AugmentedDynamics(t,y,sigma, t_now, t_next, u_now, u_next, problem)
    alpha_k = (t_next - t)/(t_next - t_now);
    beta_k = (t - t_now)/(t_next - t_now);
    u = alpha_k*u_now + beta_k * u_next;

    x = y(1:14);
    STM = reshape(y(15:14+14*14),14,14);
    STM_B = reshape(y(14*15+1 : 14*18),14,3);
    STM_C = reshape(y(14*18+1 : 14*21),14,3);
    STM_Sigma = reshape(y(14*21+1 : 14*22),14,1);
    STM_z = reshape(y(14*22+1 : 14*23),14,1);

    dx = sigma*landingDynamics(x, u, problem);
    [A, B] = dynamicsJacobians(x, u, problem);
    A_tau = sigma*A; B_tau = sigma*B;
    dPhi = A_tau*STM;
    dPhi_B = B_tau*alpha_k + A_tau*STM_B;
    dPhi_C = B_tau*beta_k + A_tau*STM_C;
    dPhi_Sigma = landingDynamics(x, u, problem) + A_tau*STM_Sigma;
    dPhi_z = -A_tau*x - B_tau*u  + A_tau*STM_z;


    dPhi = dPhi(:); dPhi_B = dPhi_B(:); dPhi_C = dPhi_C(:); dPhi_Sigma = dPhi_Sigma(:); dPhi_z = dPhi_z(:);
    dy = [dx; dPhi; dPhi_B; dPhi_C; dPhi_Sigma; dPhi_z];
end

function [X_update, U_update, sigma_update, Nu_vec, Del, Del_sigma] = solveSCvx(problem, X_ref, U_ref, sigma_ref, A_bar, B_bar, C_bar, Sigma_bar, z_bar, optimization)

    N = optimization.nodes;
    H_23 = [0 0;1 0;0 1];
    H_q = [ 0 0 1 0;
            0 0 0 1];
    for k = 1:N
        B_g(k,:) = U_ref(:,k)'/norm(U_ref(:,k));
    end

    cvx_begin quiet
    variables X(14,N) U(3,N) Nu(14,(N-1)) tof(1,1) ...
        Del(1,N) Del_sigma(1,1)% Decision Variables

    minimize(tof + optimization.weights_nu * norm(Nu(:),1) ...
        + optimization.weights_Del * norm(Del) + optimization.weights_Del_sigma*norm(Del_sigma,1));

    subject to

    % Boundary Constraints
    X(1:7,1) == problem.X0(1:7);
    X(12:14,1) == problem.X0(12:14); % Quaternions are omitted
    X(2:14,end) == problem.Xf(2:14); % Mass is omitted
    U(2,end) == 0;
    U(3, end) == 0;

    % LB
    0 <= tof;
    0 <= Del;
    0 <= Del_sigma;
    X(1,1:N-1) >= X(1,2:N); % Mass can only reduce
    X(1,end) >= problem.m_dry; % Mass lower limit enforced at end


    for k = 1:N
        tan(problem.gamma_gs)*norm(H_23'*X(2:4,k)) <= X(2,k); % Glide-slope cone angle
        norm(H_q*X(8:11,k)) <= sqrt((1 - cos(problem.theta_max))/2); % Tilt angle constraints
        norm(X(12:14,k)) <= problem.omega_max; % Rotation stabilization constraint

        problem.T_min <= B_g(k,:)*U(:,k); % Linearized T_min constraint
        norm(U(:,k)) <= problem.T_max; % T_max constraint
        cos(problem.delta_max)*norm(U(:,k)) <= U(1,k); % Thruster angle constraint
    end

    % Trust Region
    delta_X = X - X_ref;
    delta_U = U - U_ref;
    delta_sigma = tof - sigma_ref;

    dot(delta_X, delta_X) + dot(delta_U, delta_U) <= Del;
    norm(delta_sigma,1) <= Del_sigma;

    % Discretized Dynamics
    for k = 1:N-1
        X(:,k+1) == A_bar(:,:,k)*X(:,k) + B_bar(:,:,k)*U(:,k) ...
            + C_bar(:,:,k)*U(:,k+1) + Sigma_bar(:,:,k)*tof + z_bar(:,:,k) + Nu(:,k); % Dynamics Propagation
    end

    cvx_end

    if ~strcmp(cvx_status,'Solved') && ~strcmp(cvx_status,'Inaccurate/Solved')
        error('SCvx convex subproblem failed: CVX status %s. No plots were generated.', cvx_status);
    end

    fprintf('\nCVX status: %s\n', cvx_status);

    % Update values for next SCvx loop
    X_update = X;
    U_update = U;
    sigma_update = tof;
    Nu_vec = Nu(:);
    Del = Del;
    Del_sigma = Del_sigma;
end
