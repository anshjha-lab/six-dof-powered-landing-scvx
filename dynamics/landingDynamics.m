function dx = landingDynamics(x, u, problem)
%LANDINGDYNAMICS 6 DOF Nonlinear dynamics with mass and quaternions
% x (14x1): [m; N_r; N_v; q_BN; B_omega]
% u (3x1)

    m = x(1);
    N_v = x(5:7);
    q_BN = x(8:11); % q_BN(1) is the scalar part for the quaternion
    B_omega = x(12:14);

    dm = -problem.alpha_mdot*norm(u);
    dN_r = N_v;
    BN = Quaternians2DCM(q_BN);
    dN_v = BN'*u/m + problem.N_g; % gravitational force is -Up direction

    Omega = [0          -B_omega(1)  -B_omega(2)  -B_omega(3);
            B_omega(1)   0            B_omega(3)  -B_omega(2);
            B_omega(2)  -B_omega(3)    0           B_omega(1);
            B_omega(3)   B_omega(2)  -B_omega(1)   0];
    dq_BN = 1/2*Omega*q_BN;

    M_B = skew(problem.r_T)*u;

    dB_omega = problem.J_B\(M_B - skew(B_omega)*problem.J_B*B_omega);

    dx = [dm; dN_r; dN_v; dq_BN; dB_omega];
end
