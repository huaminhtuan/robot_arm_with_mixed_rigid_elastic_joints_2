function [tau_m, thetad_k] = controller_adaptive_inverse_dyn_pos_control(q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                                              qd_k, qddot_k, qddotdot_k, t_k, reg_mat)

    persistent eqd_k_1 eqddot_k_1 ethetad_k_1 ethetaddot_k_1 thetad_k_1 thetaddot_k_1 thetaddotdot_k_1...
               K_hat_k_1 Pi_q_hat_k_1 Pi_theta_hat_k_1 t_k_1;
    if isempty(eqd_k_1) || isempty(eqddot_k_1) || isempty(ethetad_k_1) || isempty(ethetaddot_k_1) ||...
       isempty(thetad_k_1) || isempty(thetaddot_k_1) || isempty(thetaddotdot_k_1) ||...
       isempty(K_hat_k_1) || isempty(Pi_q_hat_k_1) || isempty(Pi_theta_hat_k_1) || isempty(t_k_1)
        eqd_k_1 = zeros(number_of_joint,1);
        eqddot_k_1 = zeros(number_of_joint,1);
        ethetad_k_1 = zeros(number_of_elastic_joint,1);
        ethetaddot_k_1 = zeros(number_of_elastic_joint,1);
        thetad_k_1 = zeros(number_of_elastic_joint,1);
        thetaddot_k_1 = zeros(number_of_elastic_joint,1);
        thetaddotdot_k_1 = zeros(number_of_elastic_joint,1);
        Pi_q_hat_k_1 = ones(66, 1);
        Pi_theta_hat_k_1 = ones(3, 1);
        K_hat_k_1 = diag([1, 1, 1]);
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
    KPq = diag([10, 10, 10, 10, 10, 10]);
    KDq = diag([5, 5, 5, 5, 5, 5]);
    KDq_inv = inv(KDq);

    KPtheta = diag([10, 10, 10]);
    KDtheta = diag([5, 5, 5]);
    KDtheta_inv = inv(KDtheta);

    A_K = 5;
    A_piq = 5;
    A_pitheta = 5;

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
    for i=1:number_of_joint
        vars = [vars q_rdot(i)];
        vars_value = [vars_value q_rdot_k(i)];
    end
    for i=1:number_of_joint
        vars = [vars q_rdotdot(i)];
        vars_value = [vars_value q_rdotdot_k(i)];
    end
    for i=1:number_of_elastic_joint
        vars = [vars thetadot(i)];
        vars_value = [vars_value thetadot_k(i)];
    end
    for i=1:number_of_elastic_joint
        vars = [vars thetadotdot(i)];
        vars_value = [vars_value thetadotdot_k(i)];
    end

    Yq_k = double(subs(reg_mat.Yq_r, vars, vars_value));
    tau_q = Yq_k*Pi_q_hat_k_1 + KPq*eqd_k + KDq*eqddot_k;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Motor side
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    thetad_k = zeros(number_of_elastic_joint,1);
    qe_k = zeros(number_of_elastic_joint,1);
    sigma_qe = zeros(number_of_elastic_joint,1);
    k=1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % soft joints
            thetad_k(k) = tau_q(i)/K_hat_k_1(k,k) + q_k(i);
            qe_k(k) = q_k(i);
            sigma_qe(k) = sigma_q(i);
            k = k + 1;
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

    sigma_theta = ethetaddot_k + KDtheta_inv*KPtheta*ethetad_k + sigma_qe;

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
    for i=1:number_of_joint
        vars = [vars qdotdot(i)];
        vars_value = [vars_value qdotdot_k(i)];
    end
    for i=1:number_of_elastic_joint
        vars = [vars theta_rdotdot(i)];
        vars_value = [vars_value theta_rdotdot_k(i)];
    end

    Ytheta_k = double(subs(reg_mat.Ytheta_r, vars, vars_value));
    tau_me = Ytheta_k*Pi_theta_hat_k_1 + K_hat_k_1*(thetad_k - qe_k) + KPtheta*ethetad_k + KDtheta*ethetaddot_k;

    tau_m = zeros(number_of_joint,1);
    k=1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % soft joints
            tau_m(i) = tau_me(k);
            k = k + 1;
        else % rigid joints
            tau_m(i) = tau_q(i);
        end
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Adaption law
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    if t_k>0
        if t_k ~= t_k_1
            delta_t = t_k - t_k_1;
            K_hat_k = zeros(number_of_elastic_joint,number_of_elastic_joint);
            K_hat_dot_k = zeros(number_of_elastic_joint,number_of_elastic_joint);
            k=1;
            for i=1:number_of_joint
                if is_soft_joint(i) == 1 % soft joints
                    K_hat_dot_k(k,k) = A_K*(sigma_theta(k) - sigma_q(i))*(thetad_k(k) - q_k(i));
                    k = k + 1;
                end
            end
            K_hat_k = K_hat_k_1 + K_hat_dot_k.*delta_t;

            Pi_q_hat_k = zeros(66,1);
            Pi_q_hat_dot_k = zeros(66,1);
            Pi_q_hat_dot_k = A_piq*transpose(Yq_k)*sigma_q;
            Pi_q_hat_k = Pi_q_hat_k_1 + Pi_q_hat_dot_k.*delta_t;

            Pi_theta_hat_k = zeros(3,1);
            Pi_theta_hat_dot_k = zeros(3,1);
            Pi_theta_hat_dot_k = A_pitheta*transpose(Ytheta_k)*sigma_theta;
            Pi_theta_hat_k = Pi_theta_hat_k_1 + Pi_theta_hat_dot_k.*delta_t;
        else
            K_hat_k = K_hat_k_1;
            Pi_q_hat_k = Pi_q_hat_k_1;
            Pi_theta_hat_k = Pi_theta_hat_k_1;
        end
    else
        Pi_q_hat_k = ones(66, 1);
        Pi_theta_hat_k = ones(3, 1);
        K_hat_k = diag([1, 1, 1]);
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
    K_hat_k_1 = K_hat_k;
    Pi_q_hat_k_1 = Pi_q_hat_k;
    Pi_theta_hat_k_1 = Pi_theta_hat_k;
end