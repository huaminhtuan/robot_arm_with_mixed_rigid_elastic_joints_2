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
ml_ = cell(1, number_of_joint);
ml_{1} = 2.50; % kg
ml_{2} = 1.50; % kg
ml_{3} = 1.00; % kg
ml_{4} = 1.50; % kg
ml_{5} = 0.50; % kg
ml_{6} = 0.50; % kg

% Inertia matrices of the links, represented in frame i+1
Il_ = cell(1, number_of_joint);
Il_{1} = [0.4 0   0;
          0   0.5 0;
          0   0   0.4];
Il_{2} = [0.35 0.15 0.1;
          0.15 0.4  0.2;
          0.1  0.2  0.3];
Il_{3} = [0.3  0.15 0.13;
          0.15 0.25 0.2;
          0.13 0.2  0.25];
Il_{4} = [0.2  0.18 0.15;
          0.18 0.21 0.16;
          0.15 0.16 0.23];
Il_{5} = [0.1  0.08 0.07;
          0.08 0.09 0.08;
          0.07 0.08 0.09];
Il_{6} = [0.1  0.04 0.05;
          0.04 0.07 0.04;
          0.05 0.04 0.06];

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
mm_ = cell(1, number_of_joint);
mm_{1} = 1.00; % kg
mm_{2} = 1.00; % kg
mm_{3} = 1.00; % kg
mm_{4} = 0.80; % kg
mm_{5} = 0.60; % kg
mm_{6} = 0.60; % kg

% Inertia matrices of the motors, represented in frame Mi
Im_ = cell(1, number_of_joint);
Im_{1} = [0.06 0    0;
          0    0.06 0;
          0    0    0.04]*0.1;
Im_{2} = [0.06 0    0;
          0    0.06 0;
          0    0    0.04]*0.1;
Im_{3} = [0.06 0    0;
          0    0.06 0;
          0    0    0.04]*0.1;
Im_{4} = [0.04 0    0;
          0    0.04 0;
          0    0    0.03]*0.1;
Im_{5} = [0.02 0    0;
          0    0.02 0;
          0    0    0.02]*0.1;
Im_{6} = [0.02 0    0;
          0    0.02 0;
          0    0    0.02]*0.1;

% Gear ratio from the motor side
nm_ = cell(1, number_of_joint);
nm_{1} = 50;
nm_{2} = 50;
nm_{3} = 50;
nm_{4} = 60;
nm_{5} = 80;
nm_{6} = 80;

% Internal resistance of the motors
Ra_ = cell(1, number_of_joint);
Ra_{1} = 0.5;
Ra_{2} = 0.5;
Ra_{3} = 0.5;
Ra_{4} = 0.4;
Ra_{5} = 0.32;
Ra_{6} = 0.32;

% Torque coefficients of the motors
Ktau_ = cell(1, number_of_joint);
Ktau_{1} = 0.02;
Ktau_{2} = 0.02;
Ktau_{3} = 0.02;
Ktau_{4} = 0.01;
Ktau_{5} = 0.004;
Ktau_{6} = 0.004;
Ktau = diag([Ktau_{1}, Ktau_{2}, Ktau_{3}, Ktau_{4}, Ktau_{5}, Ktau_{6}]);

% Back electro-magnetic force coefficients of the motors
Kemf_ = cell(1, number_of_joint);
Kemf_{1} = 0.0001;
Kemf_{2} = 0.0001;
Kemf_{3} = 0.0001;
Kemf_{4} = 0.0001;
Kemf_{5} = 0.0001;
Kemf_{6} = 0.0001;
Kemf = diag([Kemf_{1}, Kemf_{2}, Kemf_{3}, Kemf_{4}, Kemf_{5}, Kemf_{6}]);

% Kt and Ke coefficients of the motors
Kt_ = cell(1, number_of_joint);
Ke_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Kt_{i} = nm_{i}*Ktau_{i}/Ra_{i};
    Ke_{i} = nm_{i}*nm_{i}*Kemf_{i}*Ktau_{i}/Ra_{i};
end
Kt = diag([Kt_{1}, Kt_{2}, Kt_{3}, Kt_{4}, Kt_{5}, Kt_{6}]);
Ke = diag([Ke_{1}, Ke_{2}, Ke_{3}, Ke_{4}, Ke_{5}, Ke_{6}]);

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
mu_l_ = cell(1, number_of_joint);
mu_l_{1} = 0.2;
mu_l_{2} = 0.2;
mu_l_{3} = 0.2;
mu_l_{4} = 0.15;
mu_l_{5} = 0.1;
mu_l_{6} = 0.1;
mu_l = diag([mu_l_{1}, mu_l_{2}, mu_l_{3}, mu_l_{4}, mu_l_{4}, mu_l_{6}]);

mu_m_ = cell(1, number_of_elastic_joint);
mu_m_{1} = 0.002;
mu_m_{2} = 0.002;
mu_m_{3} = 0.002;
mu_m_{4} = 0.001;
mu_m_{5} = 0.0005;
mu_m_{6} = 0.0005;
mu_m = diag([mu_m_{1}, mu_m_{2}, mu_m_{3}, mu_m_{4}, mu_m_{5}, mu_m_{6}]);

% Stiffness matrix
K_ = cell(1, number_of_elastic_joint);
K_{1} = 250;
K_{2} = 250;
K_{3} = 250;
K = diag([K_{1}, K_{2}, K_{3}]);

% Array storing frame where the motors are attached
motor_coordinate_frame = [0   % motor 1
                          1   % motor 2
                          1   % motor 3
                          3   % motor 4
                          4   % motor 5
                          6]; % motor 6