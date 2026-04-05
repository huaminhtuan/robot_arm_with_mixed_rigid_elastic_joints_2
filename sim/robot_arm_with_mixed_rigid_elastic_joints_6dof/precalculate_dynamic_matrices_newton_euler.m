clc; clear all;
pause(0.5)

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Symbolic variables
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
tic;

% Number of joints
config_set_number_of_joints;

syms q [number_of_joint 1];
syms qdot [number_of_joint 1];
syms qdotdot [number_of_joint 1];
syms theta [number_of_elastic_joint 1];
syms thetadot [number_of_elastic_joint 1];
syms thetadotdot [number_of_elastic_joint 1];

syms f_e [3 1];
syms tau_e [3 1];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% System parameters
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Load system parameters
config_system_parameters;
config_system_kinematics;
config_soft_joints;

% Load dynamic matrices
dyn_mat=load('regression_matrices_and_dynamic_parameter_vectors.mat');

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Initial conditions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
g_0 = [0;0;-g];
r_O0_O1 = transpose(H0_{1}(1:3,1:3))*(H0_{1}(1:3,3) - [0;0;0]);

omega_1_0 = transpose(H0_{1}(1:3,1:3))*[0;0;0];
omegadot_1_0 = transpose(H0_{1}(1:3,1:3))*[0;0;0];
POdotdot_1_0 = transpose(H0_{1}(1:3,1:3))*[0;0;0];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Dynamic parameters
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
m_ = dyn_mat.m_;
rOCi_ = dyn_mat.rOCi_;
r_Oip1_Ci_ = dyn_mat.r_Oip1_Ci_;
r_Oi_Oip1_ = dyn_mat.r_Oi_Oip1_;
Ibari_ = dyn_mat.Ibari_;
Imzz_ = dyn_mat.Imzz_;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Inverse dynamics
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%----------------------------------------------------------------------
% Forward recursion
%----------------------------------------------------------------------
omega_ip1_ = cell(1, number_of_joint);
omegadot_ip1_ = cell(1, number_of_joint);
POdotdot_ip1_ = cell(1, number_of_joint);
PCdotdot_ip1_ = cell(1, number_of_joint);
omegadot_m_ip1_ = cell(1, number_of_joint);

% Angular velocities, angular accelerations of links, linear velocities
% of the origin of frames
for i=1:number_of_joint
    Rip1_i = transpose(H0_{i+1}(1:3,1:3))*H0_{i}(1:3,1:3);
    omega_i_im1 = zeros(3,1);
    omegadot_i_im1 = zeros(3,1);
    POdotdot_i_im1 = zeros(3,1);
    r_Oim1_Oi = zeros(3,1);

    if i==1
        omega_i_im1 = omega_1_0;
        omegadot_i_im1 = omegadot_1_0;
        POdotdot_i_im1 = POdotdot_1_0;
        r_Oim1_Oi = r_O0_O1;
    else
        omega_i_im1 = omega_ip1_{i-1};
        omegadot_i_im1 = omegadot_ip1_{i-1};
        POdotdot_i_im1 = POdotdot_ip1_{i-1};
        r_Oim1_Oi = r_Oi_Oip1_{i-1};
    end

    omega_ip1_{i} = Rip1_i*(omega_i_im1 + qdot(i)*[0;0;1]);
    try
        omega_ip1_{i} = simplify(omega_ip1_{i}, 'Steps', 5);
    catch
    end

    omegadot_ip1_{i} = Rip1_i*(omegadot_i_im1 + qdotdot(i)*[0;0;1] + qdot(i)*cross(omega_i_im1,[0;0;1]));
    try
        omegadot_ip1_{i} = simplify(omegadot_ip1_{i}, 'Steps', 5);
    catch
    end

    POdotdot_ip1_{i} = Rip1_i*(POdotdot_i_im1 + cross(omegadot_i_im1,r_Oim1_Oi) + cross(omega_i_im1,cross(omega_i_im1,r_Oim1_Oi)));
    try
        POdotdot_ip1_{i} = simplify(POdotdot_ip1_{i}, 'Steps', 5);
    catch
    end

    PCdotdot_ip1_{i} = POdotdot_ip1_{i} + cross(omegadot_ip1_{i},rOCi_{i}) + cross(omega_ip1_{i},cross(omega_ip1_{i},rOCi_{i}));
    try
        PCdotdot_ip1_{i} = simplify(PCdotdot_ip1_{i}, 'Steps', 5);
    catch
    end
end

% Angular accelerations of the motors
k = 1;
for i=1:number_of_joint
    zip1 = transpose(H0_{motor_coordinate_frame(i)+1}(1:3,1:3))*H0_M{i}(1:3,1:3)*zMim_{i};

    omega_ip1_i = zeros(3,1);
    omegadot_ip1_i = zeros(3,1);
    if motor_coordinate_frame(i)==0
        omega_ip1_i = omega_1_0;
        omegadot_ip1_i = omegadot_1_0;
    else
        omega_ip1_i = omega_ip1_{motor_coordinate_frame(i)};
        omegadot_ip1_i = omegadot_ip1_{motor_coordinate_frame(i)};
    end

    if is_soft_joint(i) == 1 % elastic joints
        omegadot_m_ip1_{i} = omegadot_ip1_i...
            + nm_{i}*thetadotdot(k)*zip1 + nm_{i}*thetadot(k)*cross(omega_ip1_i,zip1);
        k = k+1;
    else % rigid joints
        omegadot_m_ip1_{i} = omegadot_ip1_i...
            + nm_{i}*qdotdot(i)*zip1 + nm_{i}*qdot(i)*cross(omega_ip1_i,zip1);
    end

    try
        omegadot_m_ip1_{i} = simplify(omegadot_m_ip1_{i}, 'Steps', 5);
    catch
    end
end

%----------------------------------------------------------------------
% Backward recursion
%----------------------------------------------------------------------
f_b_ip1_ = cell(1, number_of_joint);
tau_b_ip1_ = cell(1, number_of_joint);

for i=number_of_joint:-1:1
    f_b_ip1_ip1 = zeros(3,1);
    tau_b_ip1_ip1 = zeros(3,1);

    if i==number_of_joint
        f_b_ip1_ip1 = transpose(H0_{number_of_joint+1}(1:3,1:3))*f_e;
        tau_b_ip1_ip1 = transpose(H0_{number_of_joint+1}(1:3,1:3))*tau_e;
    else
        Rip1_ip2 = transpose(H0_{i+1}(1:3,1:3))*H0_{i+2}(1:3,1:3);
        f_b_ip1_ip1 = Rip1_ip2*f_b_ip1_{i+1};
        tau_b_ip1_ip1 = Rip1_ip2*tau_b_ip1_{i+1};
    end

    % Force
    f_b_ip1_{i} = f_b_ip1_ip1...
      + m_{i}*(PCdotdot_ip1_{i}-transpose(H0_{i+1}(1:3,1:3))*g_0);

    % try
    %     f_b_ip1_{i} = expand(f_b_ip1_{i});
    %     f_b_ip1_{i} = simplify(f_b_ip1_{i}, 'Steps', 5);
    % catch
    % end

    % Torque
    tau_b_ip1_{i} = tau_b_ip1_ip1 - cross(f_b_ip1_{i},rOCi_{i})...
      + cross(f_b_ip1_ip1,r_Oip1_Ci_{i}) + Ibari_{i}*omegadot_ip1_{i}...
      + cross(omega_ip1_{i}, Ibari_{i}*omega_ip1_{i});

    k = 1;
    for j=1:number_of_joint
        if motor_coordinate_frame(j)==i
            zip1 = transpose(H0_{i+1}(1:3,1:3))*H0_M{j}(1:3,1:3)*zMim_{j};
            omega_i = omega_ip1_{i};

            if is_soft_joint(j) == 1 % elastic joints
                tau_b_ip1_{i} = tau_b_ip1_{i}...
                  + nm_{j}*thetadotdot(k)*Imzz_{j}*zip1...
                  + nm_{j}*thetadot(k)*Imzz_{j}*cross(omega_i,zip1);
                k = k+1;
            else % rigid joints
                tau_b_ip1_{i} = tau_b_ip1_{i}...
                  + nm_{j}*qdotdot(j)*Imzz_{j}*zip1...
                  + nm_{j}*qdot(j)*Imzz_{j}*cross(omega_i,zip1);
            end
        end
    end

    % try
    %     tau_b_ip1_{i} = expand(tau_b_ip1_{i});
    %     tau_b_ip1_{i} = simplify(tau_b_ip1_{i}, 'Steps', 5);
    % catch
    % end
end

%----------------------------------------------------------------------
% Generalised torque
%----------------------------------------------------------------------
tau_ = cell(1, number_of_joint);

k = 1;
for i=1:number_of_joint
    Rip1_i = transpose(H0_{i+1}(1:3,1:3))*H0_{i}(1:3,1:3);
    zip1 =...
     transpose(H0_{motor_coordinate_frame(i)+1}(1:3,1:3))*H0_M{i}(1:3,1:3)*zMim_{i};
    if is_soft_joint(i) == 1 % elastic joints
        tau_{i} = K_{k}*nle_{k}*(theta(k) - nle_{k}*q(i))...
                  + nm_{i}*Imzz_{i}*transpose(omegadot_m_ip1_{i})*zip1;
        k = k+1;
    else % rigid joints
        tau_{i} = transpose(tau_b_ip1_{i})*Rip1_i*[0;0;1]...
                  + nm_{i}*Imzz_{i}*transpose(omegadot_m_ip1_{i})*zip1;
    end

    % try
    %     tau_{i} = expand(tau_{i});
    %     tau_{i} = simplify(tau_{i}, 'Steps', 5);
    % catch
    % end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Test Code
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
syms qe [number_of_elastic_joint 1];
k=1;
for i=1:number_of_joint
    if is_soft_joint(i) == 1 % soft joints
        qe(k) = q(i);
        k = k + 1;
    end
end

dyn_mat_2=load('dynamic_matrices.mat');
M = dyn_mat_2.M;
S = dyn_mat_2.S;
B = dyn_mat_2.B;
C = dyn_mat_2.C;
C1 = dyn_mat_2.C1;
C2 = dyn_mat_2.C2;
G = dyn_mat_2.G;

T1 = M*qdotdot + S*thetadotdot + C*qdot + C1*thetadot + G;
T2 = transpose(S)*qdotdot + B*thetadotdot + C2*qdot + K*nle*(theta-nle*qe);

f_e1=0;f_e2=0;f_e3=0;tau_e1=0;tau_e2=0;tau_e3=0;
q1=1;q2=1;q3=1;q4=1;q5=1;q6=1;
qdot1=1;qdot2=1;qdot3=1;qdot4=1;qdot5=1;qdot6=1;
qdotdot1=1;qdotdot2=1;qdotdot3=1;qdotdot4=1;qdotdot5=1;qdotdot6=1;
theta1=2;theta2=2;theta3=2;
thetadot1=1.5;thetadot2=1.5;thetadot3=1.5;
thetadotdot1=1.5;thetadotdot2=1.5;thetadotdot3=1.5;
k = 1;
for i=1:number_of_joint
    if is_soft_joint(i) == 0 % rigid joints
        test = subs(T1(i,1) - tau_{i});
        test = double(test);
        disp(append('rigid joint ', num2str(i), ' test: ', string(test)));
    else % elastic joints
        Rip1_i = transpose(H0_{i+1}(1:3,1:3))*H0_{i}(1:3,1:3);
        test = subs(T1(i,1) - transpose(tau_b_ip1_{i})*Rip1_i*[0;0;1]);
        test = double(test);
        disp(append('elastic joint ', num2str(i), ' test (load side): ', string(test)));

        test = subs(T2(k,1) - tau_{i});
        test = double(test);
        disp(append('elastic joint ', num2str(i), ' test (motor side): ', string(test)));
        k = k + 1;
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Save the matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
delete 'forces_torques.mat';
save('forces_torques', 'tau_', 'f_b_ip1_', 'tau_b_ip1_');
toc
