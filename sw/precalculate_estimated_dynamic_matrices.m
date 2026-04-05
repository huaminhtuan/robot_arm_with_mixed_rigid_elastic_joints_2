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

syms m [number_of_joint 1];
syms mrOCx [number_of_joint 1];
syms mrOCy [number_of_joint 1];
syms mrOCz [number_of_joint 1];
syms IOxx [number_of_joint 1];
syms IOxy [number_of_joint 1];
syms IOxz [number_of_joint 1];
syms IOyy [number_of_joint 1];
syms IOyz [number_of_joint 1];
syms IOzz [number_of_joint 1];
syms Imzz [number_of_joint 1];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% System parameters
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Load system parameters
estimate_system_parameters;
config_system_kinematics;
config_soft_joints;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Jacobian matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp('Jacobian matrices');
% Jacobian matrix for the translational movement of origin of frame i
% represented in frame i+1
JvOi_ = cell(1, number_of_joint);
for i=1:number_of_joint
    for k = 1:number_of_joint
        JvOi_{i} = [JvOi_{i} diff(PO0_{i}, q(k))];
    end

    JvOi_{i} = transpose(H0_{i+1}(1:3,1:3))*JvOi_{i};

    try
        JvOi_{i} = simplify(JvOi_{i}, 'Steps', 5);
    catch e
        fprintf(2,'%s\n',e.identifier);
        fprintf(2,'(JvOi_{%d} matrix) %s\n', i ,e.message);
    end
end

% Jacobian matrix for the rotational movement of origin of frame i
% represented in frame i+1
JwOi_ = cell(1, number_of_joint);
for i=1:number_of_joint
    for k = 1:i
        JwOi_{i} = [JwOi_{i} H0_{k}(1:3,3)];
    end

    if i < number_of_joint % if not the last joint
        for k = (i+1):number_of_joint
            JwOi_{i} = [JwOi_{i} zeros(3,1)];
        end
    end

    JwOi_{i} = transpose(H0_{i+1}(1:3,1:3))*JwOi_{i};
    try
        JwOi_{i} = simplify(JwOi_{i}, 'Steps', 5);
    catch e
        fprintf(2,'%s\n',e.identifier);
        fprintf(2,'(JwOi_{%d} matrix) %s\n', i, e.message);
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Rotational axis of the motors
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
zm_ = cell(1, number_of_joint);
for i=1:number_of_joint
    zm_{i} = transpose(H0_{motor_coordinate_frame(i)+1}(1:3,1:3))*H0_M{i}(1:3,1:3)*zMim_{i};
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Inertia matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp('Inertia matrices');
M = sym(zeros(number_of_joint, number_of_joint));
MJ = sym(zeros(number_of_joint, number_of_joint));
Mc = sym(zeros(number_of_joint, number_of_joint));
MC = sym(zeros(number_of_joint, number_of_joint));
MI = sym(zeros(number_of_joint, number_of_joint));
for i=1:number_of_joint
    Smr = [        0 -mrOCz(i)  mrOCy(i)
            mrOCz(i)         0 -mrOCx(i)
           -mrOCy(i)  mrOCx(i)         0];

    IOi = [IOxx(i) IOxy(i) IOxz(i)
           IOxy(i) IOyy(i) IOyz(i)
           IOxz(i) IOyz(i) IOzz(i)];
    MJ = MJ + m(i)*transpose(JvOi_{i})*JvOi_{i} - transpose(JvOi_{i})*Smr*JwOi_{i}...
        - transpose(transpose(JvOi_{i})*Smr*JwOi_{i}) + transpose(JwOi_{i})*IOi*JwOi_{i};

    if is_soft_joint(i) == 0 % rigid joints
        if motor_coordinate_frame(i) ~= 0
            Mc(i,:) = nm_{i}*Imzz(i)*transpose(zm_{i})*JwOi_{motor_coordinate_frame(i)};
        end

        MI(i,i) = (nm_{i}^2)*Imzz(i);
    end
end

try
    MJ = simplify(MJ, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(MJ matrix) %s\n',e.message);
end

try
    Mc = simplify(Mc, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(Mc matrix) %s\n',e.message);
end

try
    MI = simplify(MI, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(MI matrix) %s\n',e.message);
end

MC = Mc + transpose(Mc);
MJC = MJ + MC;
M = MJ + MC + MI;
try
    M = simplify(M, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(M matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Inertia matrix B of the motors (reflected through the reduction ratios)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp('Inertia matrix of the motors');
B = sym(zeros(number_of_elastic_joint, number_of_elastic_joint));
k = 1;
for i=1:number_of_joint
    if is_soft_joint(i) == 1 % elastic joints
        B(k,k) = (nm_{i}^2)*Imzz(i);
        k = k+1;
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Inertial coupling matrix S
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp('Inertial coupling matrix S');
S = sym(zeros(number_of_joint, number_of_elastic_joint));
k = 1;
for i=1:number_of_joint
    if is_soft_joint(i) == 1 % elastic joints
        if motor_coordinate_frame(i) ~= 0
            S(:,k) = nm_{i}*Imzz(i)*transpose(JwOi_{motor_coordinate_frame(i)})*zm_{i};
        end
        k = k+1;
    end
end

try
    S = simplify(S, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(S matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Coupling matrix C
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp('Coupling matrix C, C1, C2');
% Mdot_q
Mdot_q_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Mdot_q_{i} = diff(M, q(i));
    try
        Mdot_q_{i} = simplify(Mdot_q_{i}, 'Steps', 5);
    catch e
        fprintf(2,'%s\n',e.identifier);
        fprintf(2,'(Mdot_q_{%d} matrix) %s\n', i, e.message);
    end
end

% Mdot
Mdot = sym(zeros(number_of_joint, number_of_joint));
for i=1:number_of_joint
    Mdot = Mdot + Mdot_q_{i}*qdot(i);
end

% C = Mdot(q) - (1/2)*qdot^T*(aMdot(q)/aq)
% C = Mdot;
% for i=1:number_of_joint
%     C(i,:) = C(i,:) - (1/2)*transpose(qdot)*(Mdot_q_{i});
% end

% try
%     C = simplify(C, 'Steps', 5);
% catch e
%     fprintf(2,'%s\n',e.identifier);
%     fprintf(2,'(C matrix) %s\n',e.message);
% end

% Calculate C matrix using Christoffel symbols of the first type
C = (1/2)*Mdot;
for i=1:number_of_joint
    for j=1:number_of_joint
        for k=1:number_of_joint
            C(i,j) = C(i,j) + (1/2)*(Mdot_q_{j}(i,k) - Mdot_q_{i}(j,k))*qdot(k);
        end
    end
end

try
    C = simplify(C, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(C matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Coupling matrix C1
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Sdot_q
Sdot_q_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Sdot_q_{i} = diff(S, q(i));
end

% Sdot
Sdot = zeros(number_of_joint, number_of_elastic_joint);
Sdot = sym(Sdot);
for i=1:number_of_joint
    Sdot = Sdot + Sdot_q_{i}*qdot(i);
end

% C1 = Sdot(q) - qdot^T*(aSdot(q)/aq)
C1 = Sdot;
for i=1:number_of_joint
    C1(i,:) = C1(i,:) - transpose(qdot)*(Sdot_q_{i});
end

try
    C1 = simplify(C1, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(C1 matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Coupling matrix  C2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% C2 = Sdot(q)^T
C2 = transpose(Sdot);

try
    C2 = simplify(C2, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(C2 matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Gravity vector G
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp('Gravity vector');
grav_0 = [0;0;-g];
G = sym(zeros(number_of_joint, 1));

for i=1:number_of_joint
    Smr = [        0 -mrOCz(i)  mrOCy(i)
            mrOCz(i)         0 -mrOCx(i)
           -mrOCy(i)  mrOCx(i)         0];
    G = G - (m(i)*transpose(JvOi_{i}) - transpose(JwOi_{i})*transpose(Smr))*transpose(H0_{i+1}(1:3,1:3))*grav_0;
end

try
    G = simplify(G, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(G matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Regression matrices including accelerations
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp('Regression matrices');
syms mu_q [number_of_joint 1];
mu_di_q = sym(zeros(number_of_joint, number_of_joint));
for i=1:number_of_joint
    mu_di_q(i,i) = mu_q(i);
end
T1 = S*thetadotdot + C1*thetadot + (MC + MI)*qdotdot + mu_di_q*qdot;
try
    T1 = simplify(T1, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(T1 matrix) %s\n',e.message);
end
Pi1 = [];
for i=1:number_of_joint
    Pi1 = [Pi1; Imzz(i)];
end
for i=1:number_of_joint
    Pi1 = [Pi1; mu_q(i)];
end
dim = size(Pi1);
Y1 = sym(zeros(number_of_joint, dim(1)));

for i=1:number_of_joint
    for j=1:dim(1)
        cT1 = coeffs(T1(i,1), Pi1(j,1), 'All');
        size_cT1 = size(cT1);

        if size_cT1(1) ~= 1
            fprintf(2,'Something wrong when extracting coefficients of T1');
        end

        if size_cT1(2) == 1
            Y1(i,j) = 0;
        elseif size_cT1(2) == 2
            Y1(i,j) = simplify(cT1(1,1));
        else
            fprintf(2,'Something wrong when extracting coefficients of T1');
        end
    end
end

syms mu_theta [number_of_elastic_joint 1];
mu_di_theta = sym(zeros(number_of_elastic_joint, number_of_elastic_joint));
for i=1:number_of_elastic_joint
    mu_di_theta(i,i) = mu_theta(i);
end
T2 = transpose(S)*qdotdot + C2*qdot + B*thetadotdot + mu_di_theta*thetadot;
try
    T2 = simplify(T2, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(T2 matrix) %s\n',e.message);
end
Pi2 = [];
for i=1:number_of_joint
    if is_soft_joint(i) == 1 % elastic joints
        Pi2 = [Pi2; Imzz(i)];
    end
end
for i=1:number_of_elastic_joint
    Pi2 = [Pi2; mu_theta(i)];
end
dim = size(Pi2);
Y2 = sym(zeros(number_of_elastic_joint, dim(1)));

for i=1:number_of_elastic_joint
    for j=1:dim(1)
        cT2 = coeffs(T2(i,1), Pi2(j,1), 'All');
        size_cT2 = size(cT2);

        if size_cT2(1) ~= 1
            fprintf(2,'Something wrong when extracting coefficients of T2');
        end

        if size_cT2(2) == 1
            Y2(i,j) = 0;
        elseif size_cT2(2) == 2
            Y2(i,j) = simplify(cT2(1,1));
        else
            fprintf(2,'Something wrong when extracting coefficients of T2');
        end
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Dynamic parameters
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp('Substitution');
% Concentrated mass of the augumented link
m_ = cell(1, number_of_joint);
for i=1:number_of_joint
    m_{i} = ml_hat_{i};
    for k=1:number_of_joint
        if motor_coordinate_frame(k) == i
            m_{i} = m_{i} + mm_hat_{k};
        end
    end
end

% Express position vectors in frame i+1
Pl_ip1_{i} = cell(1, number_of_joint);
Pm_ip1_{i} = cell(1, number_of_joint);
PO_ip1_{i} = cell(1, number_of_joint);
for i=1:number_of_joint
    Pl_ip1_{i} = transpose(H0_{i+1}(1:3,1:3))*Pl0_{i} - transpose(H0_{i+1}(1:3,1:3))*H0_{i+1}(1:3,4);
    Pm_ip1_{i} = transpose(H0_{motor_coordinate_frame(i)+1}(1:3,1:3))*Pm0_{i} - transpose(H0_{motor_coordinate_frame(i)+1}(1:3,1:3))*H0_{motor_coordinate_frame(i)+1}(1:3,4);
    PO_ip1_{i} = transpose(H0_{i+1}(1:3,1:3))*PO0_{i} - transpose(H0_{i+1}(1:3,1:3))*H0_{i+1}(1:3,4);
    try
        Pl_ip1_{i} = simplify(Pl_ip1_{i});
    end

    try
        Pm_ip1_{i} = simplify(Pm_ip1_{i});
    end

    try
        PO_ip1_{i} = simplify(PO_ip1_{i});
    end
end

Pc_ip1_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Pc_ip1_{i} = (ml_hat_{i}/m_{i})*Pl_ip1_{i};
    for k=1:number_of_joint
        if motor_coordinate_frame(k) == i
            Pc_ip1_{i} = Pc_ip1_{i} + (mm_hat_{k}/m_{i})*Pm_ip1_{k};
        end
    end

    try
        Pc_ip1_{i} = simplify(Pc_ip1_{i});
    end
end

% Kinematic vectors 
rcli_ = cell(1, number_of_joint);
rcmi_ = cell(1, number_of_joint);
rOCi_ = cell(1, number_of_joint);
mrOC_ = cell(1, number_of_joint);
r_Oip1_Ci_ = cell(1, number_of_joint);
r_Oi_Oip1_ = cell(1, number_of_joint);

for i=1:number_of_joint
    rcli_{i} = Pl_ip1_{i} - Pc_ip1_{i};
    try
        rcli_{i} = simplify(rcli_{i});
    end

    if motor_coordinate_frame(i) == 0
        rcmi_{i} = zeros(3,1);
    else
        rcmi_{i} = Pm_ip1_{i} - Pc_ip1_{motor_coordinate_frame(i)};
        try
            rcmi_{i} = simplify(rcmi_{i});
        end
    end

    rOCi_{i} = Pc_ip1_{i} - PO_ip1_{i};
    try
        rOCi_{i} = simplify(rOCi_{i});
    end

    mrOC_{i} = m_{i}*rOCi_{i};
    try
        mrOC_{i} = simplify(mrOC_{i});
    end

    if i==number_of_joint
        r_Oip1_Ci_{i} = Pc_ip1_{i}...
            - (transpose(H0_{i+1}(1:3,1:3))*PO0_{i+1}-transpose(H0_{i+1}(1:3,1:3))*H0_{i+1}(1:3,4));
        r_Oi_Oip1_{i} = transpose(H0_{i+1}(1:3,1:3))*PO0_{i+1} - transpose(H0_{i+1}(1:3,1:3))*H0_{i+1}(1:3,4)...
            - PO_ip1_{i};
    else
        Rip1_ip2 = transpose(H0_{i+1}(1:3,1:3))*H0_{i+2}(1:3,1:3);
        r_Oip1_Ci_{i} = Pc_ip1_{i} - Rip1_ip2*PO_ip1_{i+1};
        r_Oi_Oip1_{i} = Rip1_ip2*PO_ip1_{i+1} - PO_ip1_{i};
    end
    try
        r_Oip1_Ci_{i} = simplify(r_Oip1_Ci_{i});
    end

    try
        r_Oi_Oip1_{i} = simplify(r_Oi_Oip1_{i});
    end
end

% Inertia tensor of the augumented link
Ibari_ = cell(1, number_of_joint);
IbarOi_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Srli = [ 0           -rcli_{i}(3)  rcli_{i}(2)
             rcli_{i}(3)  0           -rcli_{i}(1)
            -rcli_{i}(2)  rcli_{i}(1)  0];

    Ibarli = ml_hat_{i}*transpose(Srli)*Srli + Il_hat_{i};

    Ibarmi = zeros(3, 3);
    for k=1:number_of_joint
        if motor_coordinate_frame(k) == i
            Srmk = [ 0           -rcmi_{k}(3)  rcmi_{k}(2)
                     rcmi_{k}(3)  0           -rcmi_{k}(1)
                    -rcmi_{k}(2)  rcmi_{k}(1)  0];
            RMk_ip1 = transpose(H0_M{k}(1:3,1:3))*H0_{i+1}(1:3,1:3);

            Ibarmi = Ibarmi + mm_hat_{k}*transpose(Srmk)*Srmk + transpose(RMk_ip1)*Im_hat_{k}*RMk_ip1;
        end
    end

    Ibari_{i} = Ibarli + Ibarmi;
    try
        Ibari_{i} = simplify(Ibari_{i});
    end

    Sroci = [           0 -rOCi_{i}(3)  rOCi_{i}(2)
              rOCi_{i}(3)            0 -rOCi_{i}(1)
             -rOCi_{i}(2)  rOCi_{i}(1)            0];
    IbarOi_{i} = m_{i}*transpose(Sroci)*Sroci + Ibari_{i};
    try
        IbarOi_{i} = simplify(IbarOi_{i});
    end
end

% Inertia of motors
Imzz_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Imzz_{i} = Im_hat_{i}(3, 3);
end

% Jacobian matrix for the translational movement of center of mass of unified rigid body i
% represented in frame i+1
Jvci_ = cell(1, number_of_joint);
Pc_0_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Pc_0_{i} = H0_{i+1}(1:3,1:3)*Pc_ip1_{i} + H0_{i+1}(1:3,4);
    for k = 1:number_of_joint
        Jvci_{i} = [Jvci_{i} diff(Pc_0_{i}, q(k))];
    end

    Jvci_{i} = transpose(H0_{i+1}(1:3,1:3))*Jvci_{i};

    try
        Jvci_{i} = simplify(Jvci_{i}, 'Steps', 5);
    catch e
        fprintf(2,'%s\n',e.identifier);
        fprintf(2,'(Jvci_{%d} matrix) %s\n', i ,e.message);
    end
end

% Jacobian matrix for the rotational movement of unified rigid body i
% represented in frame i+1
Jwci_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Jwci_{i} = JwOi_{i};
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Substitution
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
m_subs = [];
mrOCx_subs = [];
mrOCy_subs = [];
mrOCz_subs = [];
IOxx_subs = [];
IOxy_subs = [];
IOxz_subs = [];
IOyy_subs = [];
IOyz_subs = [];
IOzz_subs = [];
Imzz_subs = [];
for i=1:number_of_joint
    m_subs = [m_subs; m_{i}];
    mrOCx_subs = [mrOCx_subs; mrOC_{i}(1, 1)];
    mrOCy_subs = [mrOCy_subs; mrOC_{i}(2, 1)];
    mrOCz_subs = [mrOCz_subs; mrOC_{i}(3, 1)];

    IOxx_subs = [IOxx_subs; IbarOi_{i}(1, 1)];
    IOxy_subs = [IOxy_subs; IbarOi_{i}(1, 2)];
    IOxz_subs = [IOxz_subs; IbarOi_{i}(1, 3)];
    IOyy_subs = [IOyy_subs; IbarOi_{i}(2, 2)];
    IOyz_subs = [IOyz_subs; IbarOi_{i}(2, 3)];
    IOzz_subs = [IOzz_subs; IbarOi_{i}(3, 3)];

    Imzz_subs = [Imzz_subs; Im_hat_{i}(3, 3)];
end

% M
M = subs(M,...
num2cell([transpose(m) transpose(mrOCx) transpose(mrOCy) transpose(mrOCz) transpose(IOxx) transpose(IOxy) transpose(IOxz) transpose(IOyy) transpose(IOyz) transpose(IOzz) transpose(Imzz)]), ...
num2cell([transpose(m_subs) transpose(mrOCx_subs) transpose(mrOCy_subs) transpose(mrOCz_subs) transpose(IOxx_subs) transpose(IOxy_subs) transpose(IOxz_subs) transpose(IOyy_subs) transpose(IOyz_subs) transpose(IOzz_subs) transpose(Imzz_subs)]));
M = simplify(M, 'Steps', 5);

MJ = subs(MJ,...
num2cell([transpose(m) transpose(mrOCx) transpose(mrOCy) transpose(mrOCz) transpose(IOxx) transpose(IOxy) transpose(IOxz) transpose(IOyy) transpose(IOyz) transpose(IOzz) transpose(Imzz)]), ...
num2cell([transpose(m_subs) transpose(mrOCx_subs) transpose(mrOCy_subs) transpose(mrOCz_subs) transpose(IOxx_subs) transpose(IOxy_subs) transpose(IOxz_subs) transpose(IOyy_subs) transpose(IOyz_subs) transpose(IOzz_subs) transpose(Imzz_subs)]));
MJ = simplify(MJ, 'Steps', 5);

MJC = subs(MJC,...
num2cell([transpose(m) transpose(mrOCx) transpose(mrOCy) transpose(mrOCz) transpose(IOxx) transpose(IOxy) transpose(IOxz) transpose(IOyy) transpose(IOyz) transpose(IOzz) transpose(Imzz)]), ...
num2cell([transpose(m_subs) transpose(mrOCx_subs) transpose(mrOCy_subs) transpose(mrOCz_subs) transpose(IOxx_subs) transpose(IOxy_subs) transpose(IOxz_subs) transpose(IOyy_subs) transpose(IOyz_subs) transpose(IOzz_subs) transpose(Imzz_subs)]));
MJC = simplify(MJC, 'Steps', 5);

% S
S = subs(S,...
num2cell([transpose(m) transpose(mrOCx) transpose(mrOCy) transpose(mrOCz) transpose(IOxx) transpose(IOxy) transpose(IOxz) transpose(IOyy) transpose(IOyz) transpose(IOzz) transpose(Imzz)]), ...
num2cell([transpose(m_subs) transpose(mrOCx_subs) transpose(mrOCy_subs) transpose(mrOCz_subs) transpose(IOxx_subs) transpose(IOxy_subs) transpose(IOxz_subs) transpose(IOyy_subs) transpose(IOyz_subs) transpose(IOzz_subs) transpose(Imzz_subs)]));
S = simplify(S, 'Steps', 5);

% B
B = subs(B,...
num2cell([transpose(m) transpose(mrOCx) transpose(mrOCy) transpose(mrOCz) transpose(IOxx) transpose(IOxy) transpose(IOxz) transpose(IOyy) transpose(IOyz) transpose(IOzz) transpose(Imzz)]), ...
num2cell([transpose(m_subs) transpose(mrOCx_subs) transpose(mrOCy_subs) transpose(mrOCz_subs) transpose(IOxx_subs) transpose(IOxy_subs) transpose(IOxz_subs) transpose(IOyy_subs) transpose(IOyz_subs) transpose(IOzz_subs) transpose(Imzz_subs)]));
B = simplify(B, 'Steps', 5);

% C
C = subs(C,...
num2cell([transpose(m) transpose(mrOCx) transpose(mrOCy) transpose(mrOCz) transpose(IOxx) transpose(IOxy) transpose(IOxz) transpose(IOyy) transpose(IOyz) transpose(IOzz) transpose(Imzz)]), ...
num2cell([transpose(m_subs) transpose(mrOCx_subs) transpose(mrOCy_subs) transpose(mrOCz_subs) transpose(IOxx_subs) transpose(IOxy_subs) transpose(IOxz_subs) transpose(IOyy_subs) transpose(IOyz_subs) transpose(IOzz_subs) transpose(Imzz_subs)]));
C = simplify(C, 'Steps', 5);

% C1
C1 = subs(C1,...
num2cell([transpose(m) transpose(mrOCx) transpose(mrOCy) transpose(mrOCz) transpose(IOxx) transpose(IOxy) transpose(IOxz) transpose(IOyy) transpose(IOyz) transpose(IOzz) transpose(Imzz)]), ...
num2cell([transpose(m_subs) transpose(mrOCx_subs) transpose(mrOCy_subs) transpose(mrOCz_subs) transpose(IOxx_subs) transpose(IOxy_subs) transpose(IOxz_subs) transpose(IOyy_subs) transpose(IOyz_subs) transpose(IOzz_subs) transpose(Imzz_subs)]));
C1 = simplify(C1, 'Steps', 5);

% C2
C2 = subs(C2,...
num2cell([transpose(m) transpose(mrOCx) transpose(mrOCy) transpose(mrOCz) transpose(IOxx) transpose(IOxy) transpose(IOxz) transpose(IOyy) transpose(IOyz) transpose(IOzz) transpose(Imzz)]), ...
num2cell([transpose(m_subs) transpose(mrOCx_subs) transpose(mrOCy_subs) transpose(mrOCz_subs) transpose(IOxx_subs) transpose(IOxy_subs) transpose(IOxz_subs) transpose(IOyy_subs) transpose(IOyz_subs) transpose(IOzz_subs) transpose(Imzz_subs)]));
C2 = simplify(C2, 'Steps', 5);

% G
G = subs(G,...
num2cell([transpose(m) transpose(mrOCx) transpose(mrOCy) transpose(mrOCz) transpose(IOxx) transpose(IOxy) transpose(IOxz) transpose(IOyy) transpose(IOyz) transpose(IOzz) transpose(Imzz)]), ...
num2cell([transpose(m_subs) transpose(mrOCx_subs) transpose(mrOCy_subs) transpose(mrOCz_subs) transpose(IOxx_subs) transpose(IOxy_subs) transpose(IOxz_subs) transpose(IOyy_subs) transpose(IOyz_subs) transpose(IOzz_subs) transpose(Imzz_subs)]));
G = simplify(G, 'Steps', 5);

% Y1
Y1 = subs(Y1,...
num2cell([transpose(m) transpose(mrOCx) transpose(mrOCy) transpose(mrOCz) transpose(IOxx) transpose(IOxy) transpose(IOxz) transpose(IOyy) transpose(IOyz) transpose(IOzz) transpose(Imzz)]), ...
num2cell([transpose(m_subs) transpose(mrOCx_subs) transpose(mrOCy_subs) transpose(mrOCz_subs) transpose(IOxx_subs) transpose(IOxy_subs) transpose(IOxz_subs) transpose(IOyy_subs) transpose(IOyz_subs) transpose(IOzz_subs) transpose(Imzz_subs)]));
Y1 = simplify(Y1, 'Steps', 5);

% Y2
Y2 = subs(Y2,...
num2cell([transpose(m) transpose(mrOCx) transpose(mrOCy) transpose(mrOCz) transpose(IOxx) transpose(IOxy) transpose(IOxz) transpose(IOyy) transpose(IOyz) transpose(IOzz) transpose(Imzz)]), ...
num2cell([transpose(m_subs) transpose(mrOCx_subs) transpose(mrOCy_subs) transpose(mrOCz_subs) transpose(IOxx_subs) transpose(IOxy_subs) transpose(IOxz_subs) transpose(IOyy_subs) transpose(IOyz_subs) transpose(IOzz_subs) transpose(Imzz_subs)]));
Y2 = simplify(Y2, 'Steps', 5);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Jacobian of the end-effector
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Jacobian matrix for the translational movement of the end-effector
% represented in frame 0
Pe0 = H0_{number_of_joint+1}(1:3,4);
Jve0 = [];
for i = 1:number_of_joint
    Jve0 = [Jve0 diff(Pe0, q(i))];
end
try
    Jve0 = simplify(Jve0, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(Jve0 matrix) %s\n', e.message);
end

% Jacobian matrix for the rotational movement of the end-effector
% represented in frame 0
Jwe0 = [];
for i = 1:number_of_joint
    Jwe0 = [Jwe0 H0_{i}(1:3,3)];
end

try
    Jwe0 = simplify(Jwe0, 'Steps', 5);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(Jwe0 matrix) %s\n', e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Save the matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
delete 'estimated_dynamic_matrices.mat';
save('estimated_dynamic_matrices',...
    'MJ', 'MJC', 'S', 'B', 'C', 'C1', 'C2', 'G', 'Y1', 'Y2', 'Jve0', 'Jwe0');

filename = 'estimated_dynamic_matrices.m';
delete(filename);
file = fopen(filename, 'wt');

fprintf(file, strcat('M = zeros(', num2str(number_of_joint), ',', num2str(number_of_joint), ');\n'));
for i=1:number_of_joint
    for j=1:number_of_joint
        fprintf(file, strcat('M(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(M(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('MJ = zeros(', num2str(number_of_joint), ',', num2str(number_of_joint), ');\n'));
for i=1:number_of_joint
    for j=1:number_of_joint
        fprintf(file, strcat('MJ(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(MJ(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('MJC = zeros(', num2str(number_of_joint), ',', num2str(number_of_joint), ');\n'));
for i=1:number_of_joint
    for j=1:number_of_joint
        fprintf(file, strcat('MJC(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(MJC(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('S = zeros(', num2str(number_of_joint), ',', num2str(number_of_elastic_joint), ');\n'));
for i=1:number_of_joint
    for j=1:number_of_elastic_joint
        fprintf(file, strcat('S(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(S(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('B = zeros(', num2str(number_of_elastic_joint), ',', num2str(number_of_elastic_joint), ');\n'));
for i=1:number_of_elastic_joint
    fprintf(file, strcat('B(', num2str(i), ',', num2str(i), ')', ' = %s;\n'), char(B(i,i)));
end

fprintf(file, '\n');

fprintf(file, strcat('C = zeros(', num2str(number_of_joint), ',', num2str(number_of_joint), ');\n'));
for i=1:number_of_joint
    for j=1:number_of_joint
        fprintf(file, strcat('C(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(C(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('C1 = zeros(', num2str(number_of_joint), ',', num2str(number_of_elastic_joint), ');\n'));
for i=1:number_of_joint
    for j=1:number_of_elastic_joint
        fprintf(file, strcat('C1(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(C1(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('C2 = zeros(', num2str(number_of_elastic_joint), ',', num2str(number_of_joint), ');\n'));
for i=1:number_of_elastic_joint
    for j=1:number_of_joint
        fprintf(file, strcat('C2(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(C2(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('G = zeros(', num2str(number_of_joint), ', 1);\n'));
for i=1:number_of_joint
    fprintf(file, strcat('G(', num2str(i), ', 1) = %s;\n'), char(G(i,1)));
end

fprintf(file, '\n');

fprintf(file, strcat('Jve0 = zeros(', num2str(3), ',', num2str(number_of_joint), ');\n'));
for i=1:3
    for j=1:number_of_joint
        fprintf(file, strcat('Jve0(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(Jve0(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('Jwe0 = zeros(', num2str(3), ',', num2str(number_of_joint), ');\n'));
for i=1:3
    for j=1:number_of_joint
        fprintf(file, strcat('Jwe0(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(Jwe0(i,j)));
    end
end

fprintf(file, '\n');

dim = size(Pi1);
fprintf(file, strcat('Y1 = zeros(', num2str(number_of_joint), ',', num2str(dim(1)), ');\n'));
for i=1:3
    for j=1:number_of_joint
        fprintf(file, strcat('Y1(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(Y1(i,j)));
    end
end

fprintf(file, '\n');

dim = size(Pi2);
fprintf(file, strcat('Y2 = zeros(', num2str(number_of_elastic_joint), ',', num2str(dim(1)), ');\n'));
for i=1:3
    for j=1:number_of_joint
        fprintf(file, strcat('Y2(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(Y2(i,j)));
    end
end

fclose(file);

file = fopen(filename,'r');
f=fread(file,'*char')';
fclose(file);

for i=1:number_of_joint
    f = regexprep(f, strcat('q', num2str(i)), strcat('q_k(', num2str(i), ')'));
    f = regexprep(f, strcat('qdot', num2str(i)), strcat('qdot_k(', num2str(i), ')'));
    f = regexprep(f, strcat('qdotdot', num2str(i)), strcat('qdotdot_k(', num2str(i), ')'));
    f = regexprep(f, strcat('theta', num2str(i)), strcat('theta_k(', num2str(i), ')'));
    f = regexprep(f, strcat('thetadot', num2str(i)), strcat('thetadot_k(', num2str(i), ')'));
    f = regexprep(f, strcat('thetadotdot', num2str(i)), strcat('thetadotdot_k(', num2str(i), ')'));
end

file  = fopen(filename,'w');
fprintf(file,'%s',f);
fclose(file);

toc
