%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% This file is used for storing system constants, such as mass, inertia
% matrices, etc.
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% System constants
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Gravitational acceleration constant
g = 9.81; % m/s^2

% Mass of the links
ml_hat_ = cell(1, number_of_joint);
ml_hat_{1} = 0.40; % kg
ml_hat_{2} = 0.20; % kg
ml_hat_{3} = 0.20; % kg
ml_hat_{4} = 0.10; % kg
ml_hat_{5} = 0.08; % kg
ml_hat_{6} = 0.08; % kg

% Inertia matrices of the links, represented in frame i+1
Il_hat_ = cell(1, number_of_joint);
Il_hat_{1} = [0.3 0   0;
              0   0.2 0;
              0   0   0.1];
Il_hat_{2} = [0.2  0.1  0.04;
              0.1  0.18 0.05;
              0.04 0.05 0.2];
Il_hat_{3} = [0.12 0.06 0.07;
              0.06 0.11 0.03;
              0.07 0.03 0.15];
Il_hat_{4} = [0.09  0.09 0.05;
              0.09 0.08 0.04;
              0.05 0.04 0.1];
Il_hat_{5} = [0.06 0.03 0.02;
              0.03 0.03 0.04;
              0.02 0.04 0.07];
Il_hat_{6} = [0.06 0.02 0.02;
              0.02 0.03 0.04;
              0.02 0.04 0.07];

% Gear ratio from the load side
nle_ = cell(1, number_of_elastic_joint);
nle_{1} = 1;
nle_{2} = 1;
nle_{3} = 1;
nle = [nle_{1} 0       0
       0       nle_{2} 0
       0       0       nle_{3}];

% Length of the links
l0 = 0.107; % m
l1 = 0.046; % m
l2 = 0.2; % m
l3 = 0.0268; % m
l4 = 0.1905; % m
l5 = 0.044; % m

% Mass of the motors
mm_hat_ = cell(1, number_of_joint);
mm_hat_{1} = 0.20; % kg
mm_hat_{2} = 0.20; % kg
mm_hat_{3} = 0.20; % kg
mm_hat_{4} = 0.10; % kg
mm_hat_{5} = 0.05; % kg
mm_hat_{6} = 0.05; % kg

% Inertia matrices of the motors, represented in frame Mi
Im_hat_ = cell(1, number_of_joint);
Im_hat_{1} = [0.06 0    0;
              0    0.06 0;
              0    0    0.04]*0.1;
Im_hat_{2} = [0.06 0    0;
              0    0.06 0;
              0    0    0.04]*0.1;
Im_hat_{3} = [0.06 0    0;
              0    0.06 0;
              0    0    0.04]*0.1;
Im_hat_{4} = [0.04 0    0;
              0    0.04 0;
              0    0    0.03]*0.1;
Im_hat_{5} = [0.02 0    0;
              0    0.02 0;
              0    0    0.02]*0.1;
Im_hat_{6} = [0.02 0    0;
              0    0.02 0;
              0    0    0.02]*0.1;

% Gear ratio from the motor side
nm_ = cell(1, number_of_joint);
nm_{1} = 150;
nm_{2} = 90;
nm_{3} = 90;
nm_{4} = 99;
nm_{5} = 210;
nm_{6} = 210;

% Armature resistance of the motors
Ra_hat_ = cell(1, number_of_joint);
Ra_hat_{1} = 0.01;
Ra_hat_{2} = 0.01;
Ra_hat_{3} = 0.01;
Ra_hat_{4} = 0.01;
Ra_hat_{5} = 0.01;
Ra_hat_{6} = 0.01;

% Torque coefficients of the motors
Ktau_hat_ = cell(1, number_of_joint);
Ktau_hat_{1} = 1.3;
Ktau_hat_{2} = 1.3;
Ktau_hat_{3} = 1.3;
Ktau_hat_{4} = 0.8;
Ktau_hat_{5} = 0.4;
Ktau_hat_{6} = 0.4;
Ktau_hat = diag([Ktau_hat_{1}, Ktau_hat_{2}, Ktau_hat_{3}, Ktau_hat_{4}, Ktau_hat_{5}, Ktau_hat_{6}]);

% Back electromotive force coefficients of the motors
Kemf_hat_ = cell(1, number_of_joint);
Kemf_hat_{1} = 0.0001;
Kemf_hat_{2} = 0.0001;
Kemf_hat_{3} = 0.0001;
Kemf_hat_{4} = 0.0001;
Kemf_hat_{5} = 0.0001;
Kemf_hat_{6} = 0.0001;
Kemf_hat = diag([Kemf_hat_{1}, Kemf_hat_{2}, Kemf_hat_{3}, Kemf_hat_{4}, Kemf_hat_{5}, Kemf_hat_{6}]);

% Kt and Ke coefficients of the motors
Kt_hat_ = cell(1, number_of_joint);
Ke_hat_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Kt_hat_{i} = nm_{i}*Ktau_hat_{i}/Ra_hat_{i};
    Ke_hat_{i} = nm_{i}*nm_{i}*Kemf_hat_{i}*Ktau_hat_{i}/Ra_hat_{i};
end
Kt_hat = diag([Kt_hat_{1}, Kt_hat_{2}, Kt_hat_{3}, Kt_hat_{4}, Kt_hat_{5}, Kt_hat_{6}]);
Ke_hat = diag([Ke_hat_{1}, Ke_hat_{2}, Ke_hat_{3}, Ke_hat_{4}, Ke_hat_{5}, Ke_hat_{6}]);

% Rotational axes of the motors, represented in frame Mi
zMim_ = cell(1, number_of_joint);
zMim_{1} = [0
            0
            1];
zMim_{2} = [0
            0
            1];
zMim_{3} = [0
            0
            1];
zMim_{4} = [0
            0
            1];
zMim_{5} = [0
            0
            1];
zMim_{6} = [0
            0
            1];

% Vicous friction coefficient matrix
mu_l_hat_ = cell(1, number_of_joint);
mu_l_hat_{1} = 0.1;
mu_l_hat_{2} = 0.1;
mu_l_hat_{3} = 0.1;
mu_l_hat_{4} = 0.07;
mu_l_hat_{5} = 0.05;
mu_l_hat_{6} = 0.05;
mu_l_hat = diag([mu_l_hat_{1}, mu_l_hat_{2}, mu_l_hat_{3}, mu_l_hat_{4}, mu_l_hat_{5}, mu_l_hat_{6}]);

mu_m_hat_ = cell(1, number_of_elastic_joint);
mu_m_hat_{1} = 0.001;
mu_m_hat_{2} = 0.001;
mu_m_hat_{3} = 0.001;
mu_m_hat_{4} = 0.0005;
mu_m_hat_{5} = 0.00002;
mu_m_hat_{6} = 0.00002;
mu_m_hat = diag([mu_m_hat_{1}, mu_m_hat_{2}, mu_m_hat_{3}, mu_m_hat_{4}, mu_m_hat_{5}, mu_m_hat_{6}]);

% mu_di_
mu_di_hat_ = cell(1, number_of_joint);
for i=1:number_of_joint
    mu_di_hat_{i} = mu_m_hat_{i} + Ke_hat_{i};
end

% Stiffness matrix
K_hat_ = cell(1, number_of_elastic_joint);
K_hat_{1} = 20;
K_hat_{2} = 90;
K_hat_{3} = 90;
K_hat = diag([K_hat_{1}, K_hat_{2}, K_hat_{3}]);

% Array storing frame where the motors are attached
motor_coordinate_frame = [0   % motor 1
                          1   % motor 2
                          1   % motor 3
                          3   % motor 4
                          4   % motor 5
                          6]; % motor 6