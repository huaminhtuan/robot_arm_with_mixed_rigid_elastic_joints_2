function [tau_m, thetad_k] = controller_inverse_dyn_pos_control(q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                                              qd_k, qddot_k, qddotdot_k, t_k, dyn_mat)

    persistent eqd_k_1 eqddot_k_1 ethetad_k_1 ethetaddot_k_1 thetad_k_1 thetaddot_k_1 thetaddotdot_k_1...
               t_k_1;
    if isempty(eqd_k_1) || isempty(eqddot_k_1) || isempty(ethetad_k_1) || isempty(ethetaddot_k_1) ||...
       isempty(thetad_k_1) || isempty(thetaddot_k_1) || isempty(thetaddotdot_k_1) ||...
       isempty(t_k_1)
        eqd_k_1 = [0;0;0];
        eqddot_k_1 = [0;0;0];
        ethetad_k_1 = 0;
        ethetaddot_k_1 = 0;
        thetad_k_1 = 0;
        thetaddot_k_1 = 0;
        thetaddotdot_k_1 = 0;
        t_k_1 = 0;
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Joint and motor variables
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Number of joints
    config_set_number_of_joints;

    % Joint and motor variables
    syms q [number_of_joint 1];
    syms qdot [number_of_joint 1];
    syms qdotdot [number_of_joint 1];
    syms theta [number_of_elastic_joint 1];
    syms thetadot [number_of_elastic_joint 1];
    syms thetadotdot [number_of_elastic_joint 1];

    syms q_rdot [number_of_joint 1];
    syms q_rdotdot [number_of_joint 1];
    syms theta_rdotdot [number_of_elastic_joint 1];

    % Load system parameters
    config_system_parameters;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Controller parameters
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    KPq = diag([121, 121, 121, 121, 121, 121]);
    KDq = diag([22, 22, 22, 22, 22, 22]);
    KDq_inv = inv(KDq);

    KPtheta = diag([1700, 1700, 1700]);
    KDtheta = diag([500, 450, 450]);
    KDtheta_inv = inv(KDtheta);

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Joint side
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Calculate error
    eqd_k = qd_k - q_k;

    if t_k>0
        if t_k ~= t_k_1
            delta_t = t_k - t_k_1;
            eqddot_k = (eqd_k - eqd_k_1)./delta_t;
        else
            eqddot_k = eqddot_k_1;
        end
    else
        eqddot_k = zeros(number_of_joint,1);
    end

    q_rdot_k = qddot_k + KDq_inv*KPq*eqd_k;
    q_rdotdot_k = qddotdot_k + KDq_inv*KPq*eqddot_k;

    sigma_q = eqddot_k + KDq_inv*KPq*eqd_k;

    % Substitution
   	vars = [];
    vars_value = [];
    for i=1:number_of_joint
        vars = [vars q(i)];
        vars_value = [vars_value q_k(i)];
    end
    for i=1:number_of_joint
        vars = [vars qdot(i)];
        vars_value = [vars_value qdot_k(i)];
    end
    for i=1:number_of_elastic_joint
        vars = [vars theta(i)];
        vars_value = [vars_value theta_k(i)];
    end
    for i=1:number_of_elastic_joint
        vars = [vars thetadot(i)];
        vars_value = [vars_value thetadot_k(i)];
    end

    M = double(subs(dyn_mat.M, vars, vars_value));
    B = double(dyn_mat.B);
    S = double(subs(dyn_mat.S, vars, vars_value));
    C = double(subs(dyn_mat.C, vars, vars_value));
    C1 = double(subs(dyn_mat.C1, vars, vars_value));
    C2 = double(subs(dyn_mat.C2, vars, vars_value));
    G = double(subs(dyn_mat.G, vars, vars_value));

    tau_q = M*q_rdotdot_k + S*thetadotdot_k + C*q_rdot_k + C1*thetadot_k + G + KPq*eqd_k + KDq*eqddot_k;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Motor side
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    thetad_k = 0;
    qe_k = 0;
    sigma_qe = 0;
    k=1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % elastic joints
            thetad_k(k) = tau_q(i)/K(k,k) + q_k(i);
            qe_k(k) = q_k(i);
            sigma_qe(k) = sigma_q(i);
            k = k+1;
        end
    end

    if t_k>0
        if t_k ~= t_k_1
            delta_t = t_k - t_k_1;
            thetaddot_k = (thetad_k - thetad_k_1)./delta_t;
            thetaddotdot_k = (thetaddot_k - thetaddot_k_1)./delta_t;
        else
            thetaddot_k = thetaddot_k_1;
            thetaddotdot_k = thetaddotdot_k_1;
        end
    else
        thetaddot_k = zeros(number_of_elastic_joint,1);
        thetaddotdot_k = zeros(number_of_elastic_joint,1);
    end

    % Calculate error
    ethetad_k = thetad_k - theta_k;

    if t_k>0
        if t_k ~= t_k_1
            delta_t = t_k - t_k_1;
            ethetaddot_k = (ethetad_k - ethetad_k_1)./delta_t;
        else
            ethetaddot_k = ethetaddot_k_1;
        end
    else
        ethetaddot_k = zeros(number_of_elastic_joint,1);
    end

    theta_rdotdot_k = thetaddotdot_k + KDtheta_inv*KPtheta*ethetaddot_k + sigma_qe;

    % Substitution
    tau_me = transpose(S)*qdotdot_k + B*theta_rdotdot_k + C2*qdot_k + K*(thetad_k - qe_k) + KPtheta*ethetad_k + KDtheta*ethetaddot_k;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Motor torques
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    tau_m = zeros(number_of_joint,1);
    k=1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % elastic joints
            tau_m(i) = tau_me(k);
            k = k+1;
        else % rigid joints
            tau_m(i) = tau_q(i);
        end
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Prepare for the next loop
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    t_k_1 = t_k;
    eqd_k_1 = eqd_k;
    eqddot_k_1 = eqddot_k;
    ethetad_k_1 = ethetad_k;
    ethetaddot_k_1 = ethetaddot_k;
    thetad_k_1 = thetad_k;
    thetaddot_k_1 = thetaddot_k;
    thetaddotdot_k_1 = thetaddotdot_k;
end