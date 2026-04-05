function [v_control, thetad_k, uq_ct, uq_ro, uq_tr, utheta_ct, utheta_ro, utheta_tr, PHI] = controller_adaptive_robust_2_loop_control(...
    q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
    qd_k, qddot_k, qddotdot_k, t_k, dyn_mat)

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % System parameters
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Number of joints
    config_set_number_of_joints;

    % Load system parameters
    estimate_system_parameters;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % 
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    persistent PHI1 PHI2 PHI3 PHI4...
               thetad_k_1 thetaddot_k_1 thetaddotdot_k_1...
               t_k_1;
    if isempty(thetad_k_1) || isempty(thetaddot_k_1) || isempty(thetaddotdot_k_1) ||...
       isempty(t_k_1)
        PHI1 = zeros((number_of_joint-number_of_elastic_joint), 1);
        PHI2 = zeros((number_of_joint-number_of_elastic_joint), 1);
        PHI3 = zeros(number_of_elastic_joint, 1);
        PHI4 = zeros(number_of_elastic_joint, 1);
        r=1;
        e=1;
        Imzz_ = dyn_mat.Imzz_;
        for i=1:number_of_joint
            if is_soft_joint(i) == 0 % rigid joints
                PHI1(r) = mu_di_hat_{i};
                PHI2(r) = (nm_{i}^2)*Imzz_{i};
                r = r+1;
            else % elastic joints
                PHI3(e) = mu_di_hat_{i};
                PHI4(e) = (nm_{i}^2)*Imzz_{i};
                e = e+1;
            end
        end

        thetad_k_1 = 0;
        thetaddot_k_1 = 0;
        thetaddotdot_k_1 = 0;
        t_k_1 = 0;
    end

    delta_t = t_k - t_k_1;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Controller parameters
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Adaptive coefficients
    Lambda_1 = diag([5,5]);
    Lambda_2 = diag([5,5]);
    
    Lambda_3 = diag([5]);
    Lambda_4 = diag([5]);

    % Adaptive parameters
    mu_di_mr_hat = zeros(number_of_joint, number_of_joint);
    MI_hat = zeros(number_of_joint, number_of_joint);
    mu_di_me_hat = zeros(number_of_elastic_joint, number_of_elastic_joint);
    B_hat = zeros(number_of_elastic_joint, number_of_elastic_joint);
    r=1;
    e=1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 0 % rigid joints
            mu_di_mr_hat(i,i) = PHI1(r);
            MI_hat(i,i) = PHI2(r);
            r = r+1;
        else % elastic joints
            mu_di_me_hat(e,e) = PHI3(e);
            B_hat(e,e) = PHI4(e);
            e = e+1;
        end
    end

    % Controller gains
    KPq = diag([150,150,150]); %150,150,150
    KDq = diag([20,20,30]); %20,20,30
    KPr = diag([30,30,0]); %30,30,0
    KDr = diag([10,10,0]); %10,10,0
    KPe = diag([350]); %350
    KDe = diag([30]); %30

    % Robust gains
    rho1 = 150; %150
    rho2 = 180; %180

    % Dead zone limits
    lim_rig_joints = 0.523599;
    lim_ela_joints = 0.523599;

    % Inversion of estimated torque coefficient matrices
    K_tr_hat_inv = zeros(number_of_joint, number_of_joint);
    for i=1:number_of_joint
        if is_soft_joint(i) == 0 % rigid joints
            K_tr_hat_inv(i,i) = 1/Kt_hat_{i};
        else % elastic joints
            K_tr_hat_inv(i,i) = 0.001;
        end
    end

    K_te_hat_inv = zeros(number_of_elastic_joint, number_of_elastic_joint);
    k = 1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % elastic joints
            K_te_hat_inv(k,k) = 1/Kt_hat_{i};
            k = k+1;
        end
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Joint and motor variables
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    syms q [number_of_joint 1];
    syms qdot [number_of_joint 1];
    syms qdotdot [number_of_joint 1];
    syms theta [number_of_elastic_joint 1];
    syms thetadot [number_of_elastic_joint 1];
    syms thetadotdot [number_of_elastic_joint 1];

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Substitution
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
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

    MJC_hat = double(subs(dyn_mat.MJC_hat, vars, vars_value));
    B_hat = double(dyn_mat.B_hat);
    S_hat = double(subs(dyn_mat.S_hat, vars, vars_value));
    C_hat = double(subs(dyn_mat.C_hat, vars, vars_value));
    C1_hat = double(subs(dyn_mat.C1_hat, vars, vars_value));
    C2_hat = double(subs(dyn_mat.C2_hat, vars, vars_value));
    G_hat = double(subs(dyn_mat.G_hat, vars, vars_value));

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Joint side
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Calculate error
    eqd_k = qd_k - q_k;
    eqddot_k = qddot_k - qdot_k;

    % Control signals from the joint side
    xi_hat = S_hat*thetadotdot_k + C1_hat*thetadot_k + G_hat;
    uq_ct = K_tr_hat_inv*(MJC_hat*qddotdot_k + C_hat*qddot_k + xi_hat + KPq*eqd_k + KDq*eqddot_k);
    uq_tr = K_tr_hat_inv*(KPr*eqd_k + KDr*eqddot_k + MI_hat*qdotdot_k + mu_di_mr_hat*qdot_k);
    if norm(eqddot_k,2)<0.087266
        uq_ro = zeros(number_of_joint,1);
    else
        uq_ro = rho1*K_tr_hat_inv*eqddot_k/norm(eqddot_k,2);
    end
    uq = uq_ct + uq_ro + uq_tr;

    % Desired motor positions of the elastic joints
    thetad_k = zeros(number_of_elastic_joint, 1);
    k = 1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % elastic joints
            delta_d = uq(i)/K_hat_{k};
            if delta_d > 0.523599
                thetad_k(k) = qd_k(i) + 0.523599;
            elseif delta_d < -0.523599
                thetad_k(k) = qd_k(i) - 0.523599;
            else
                thetad_k(k) = delta_d + qd_k(i);
            end
            k = k+1;
        end
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Motor side
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    qe_k = zeros(number_of_elastic_joint, 1);

    k=1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % elastic joints
            qe_k(k) = q_k(i);
            k = k+1;
        end
    end

    if t_k>0
        if t_k ~= t_k_1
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
    ethetaddot_k = thetaddot_k - thetadot_k;

    utheta_ct = K_te_hat_inv*(transpose(S_hat)*qdotdot_k + C2_hat*qdot_k + K_hat*(thetad_k-qe_k));
    utheta_tr = K_te_hat_inv*(KPe*ethetad_k + KDe*ethetaddot_k + B_hat*thetadotdot_k + mu_di_me_hat*thetadot_k);
    if norm(ethetad_k,2)<0.087266
        utheta_ro = zeros(number_of_elastic_joint,1);
    else
        utheta_ro = rho2*K_te_hat_inv*ethetad_k/norm(ethetad_k,2);
    end
    utheta = utheta_ct + utheta_ro + utheta_tr;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % adaption law
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    eqdr_k = zeros((number_of_joint-number_of_elastic_joint), 1);
    eqdrdot_k = zeros((number_of_joint-number_of_elastic_joint), 1);
    Qdot_k = zeros((number_of_joint-number_of_elastic_joint), (number_of_joint-number_of_elastic_joint));
    Qdotdot_k = zeros((number_of_joint-number_of_elastic_joint), (number_of_joint-number_of_elastic_joint));
    THETAdot_k = zeros(number_of_elastic_joint, number_of_elastic_joint);
    THETAdotdot_k = zeros(number_of_elastic_joint, number_of_elastic_joint);
    r=1;
    e=1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 0 % rigid joints
            eqdr_k(r) = eqd_k(i);
            eqdrdot_k(r) = eqddot_k(i);
            Qdot_k(r,r) = qdot_k(i);
            Qdotdot_k(r,r) = qdotdot_k(i);
            r = r+1;
        else % elastic joints
            THETAdot_k(e,e) = thetadot_k(e);
            THETAdotdot_k(e,e) = thetadotdot_k(e);
            e = e+1;
        end
    end
    
    % Joint side
    if norm(eqdr_k,1)>=lim_rig_joints
        PHI1_dot = Lambda_1*Qdot_k*eqdrdot_k;
        PHI2_dot = Lambda_2*Qdotdot_k*eqdrdot_k;
    else
        PHI1_dot = zeros((number_of_joint-number_of_elastic_joint), 1);
        PHI2_dot = zeros((number_of_joint-number_of_elastic_joint), 1);
    end

    PHI1 = PHI1 + PHI1_dot*delta_t;
    PHI2 = PHI2 + PHI2_dot*delta_t;

    for i=1:(number_of_joint-number_of_elastic_joint)
        if PHI1(i)>0.01
            PHI1(i) = 0.01;
        elseif PHI1(i)<0.00001
            PHI1(i) = 0.00001;
        end
        if PHI2(i)>15
            PHI2(i) = 15;
        elseif PHI2(i)<0.9
            PHI2(i) = 0.9;
        end
    end

    % Motor side
    if norm(ethetad_k,1)>=lim_ela_joints
        PHI3_dot = Lambda_3*THETAdot_k*ethetad_k;
        PHI4_dot = Lambda_4*THETAdotdot_k*ethetad_k;
    else
        PHI3_dot = zeros(number_of_elastic_joint, 1);
        PHI4_dot = zeros(number_of_elastic_joint, 1);
    end

    PHI3 = PHI3 + PHI3_dot*delta_t;
    PHI4 = PHI4 + PHI4_dot*delta_t;

    for i=1:number_of_elastic_joint
        if PHI3(i)>0.01
            PHI3(i) = 0.01;
        elseif PHI3(i)<0.00001
            PHI3(i) = 0.00001;
        end
        if PHI4(i)>15
            PHI4(i) = 15;
        elseif PHI4(i)<0.9
            PHI4(i) = 0.9;
        end
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Motor torques
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    v_control = zeros(number_of_joint,1);
    k=1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 0 % rigid joints
            v_control(i) = uq(i);
        else % elastic joints
            v_control(i) = utheta(k);
            k = k+1;
        end
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Prepare for the next loop
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    t_k_1 = t_k;
    thetad_k_1 = thetad_k;
    thetaddot_k_1 = thetaddot_k;
    thetaddotdot_k_1 = thetaddotdot_k;
    PHI = [PHI1; PHI2; PHI3; PHI4];
end