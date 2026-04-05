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

% Gear ratio from the load side
nle_ = cell(1, number_of_elastic_joint);
nle_{1} = 1;
nle = nle_{1};

% Length of the links
l0 = 0.107; % m
l1 = 0.046; % m
l2 = 0.2; % m
l3 = 0.0268; % m

% Mass of the motors
mm_ = cell(1, number_of_joint);
mm_{1} = 1.00; % kg
mm_{2} = 1.00; % kg
mm_{3} = 1.00; % kg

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

% Gear ratio from the motor side
nm_ = cell(1, number_of_joint);
nm_{1} = 50;
nm_{2} = 50;
nm_{3} = 50;

% Internal resistance of the motors
Ra_ = cell(1, number_of_joint);
Ra_{1} = 0.01;
Ra_{2} = 0.01;
Ra_{3} = 0.01;

% Torque coefficients of the motors
Ktau_ = cell(1, number_of_joint);
Ktau_{1} = 0.002;
Ktau_{2} = 0.002;
Ktau_{3} = 0.002;
Ktau = diag([Ktau_{1}, Ktau_{2}, Ktau_{3}]);

% Back electro-magnetic force coefficients of the motors
Kemf_ = cell(1, number_of_joint);
Kemf_{1} = 0.0001;
Kemf_{2} = 0.0001;
Kemf_{3} = 0.0001;
Kemf = diag([Kemf_{1}, Kemf_{2}, Kemf_{3}]);

% Kt and Ke coefficients of the motors
Kt_ = cell(1, number_of_joint);
Ke_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Kt_{i} = nm_{i}*Ktau_{i}/Ra_{i};
    Ke_{i} = nm_{i}*nm_{i}*Kemf_{i}*Ktau_{i}/Ra_{i};
end
Kt = diag([Kt_{1}, Kt_{2}, Kt_{3}]);
Ke = diag([Ke_{1}, Ke_{2}, Ke_{3}]);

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

% Vicous friction coefficient matrix
mu_l_ = cell(1, number_of_joint);
mu_l_{1} = 0.00;
mu_l_{2} = 0.00;
mu_l_{3} = 0.00;
mu_l = diag([mu_l_{1}, mu_l_{2}, mu_l_{3}]);

mu_m_ = cell(1, number_of_elastic_joint);
mu_m_{1} = 0.000;
mu_m_{2} = 0.000;
mu_m_{3} = 0.000;
mu_m = diag([mu_m_{1}, mu_m_{2}, mu_m_{3}]);

% Stiffness matrix
K_ = cell(1, number_of_elastic_joint);
K_{1} = 1000;
K = diag([K_{1}]);

% Array storing frame where the motors are attached
motor_coordinate_frame = [0   % motor 1
                          1   % motor 2
                          1]; % motor 3