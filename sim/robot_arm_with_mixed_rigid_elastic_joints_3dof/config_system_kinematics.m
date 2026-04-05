%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Denavit-Hartenberg matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% H0_1 = [[1, 0, 0,  0]
%         [0, 1, 0,  0]
%         [0, 0, 1, l0]
%         [0, 0, 0,  1]];

% H1_2 = [[cos(q1), 0,  sin(q1),  0]
%         [sin(q1), 0, -cos(q1),  0]
%         [      0, 1,        0, l1]
%         [      0, 0,        0,  1]];

% H2_3 = [[cos(q2), -sin(q2), 0, l2*cos(q2)]
%         [sin(q2),  cos(q2), 0, l2*sin(q2)]
%         [      0,        0, 1,          0]
%         [      0,        0, 0,          1]];

% H3_4 = [[-sin(q3),  0, -cos(q3), -l3*sin(q3)]
%         [ cos(q3),  0, -sin(q3),  l3*cos(q3)]
%         [       0, -1,        0,           0]
%         [       0,  0,        0,           1]];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Homogeneous matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
H0_ = cell(1, number_of_joint+1);
% Joint 1
H0_{1} = [[1, 0, 0,  0]
          [0, 1, 0,  0]
          [0, 0, 1, l0]
          [0, 0, 0,  1]];

% Joint 2
H0_{2} = [[cos(q1), 0,  sin(q1),       0]
          [sin(q1), 0, -cos(q1),       0]
          [      0, 1,        0, l0 + l1]
          [      0, 0,        0,       1]];

% Joint 3
H0_{3} = [[cos(q1)*cos(q2), -cos(q1)*sin(q2),  sin(q1),   l2*cos(q1)*cos(q2)]
          [cos(q2)*sin(q1), -sin(q1)*sin(q2), -cos(q1),   l2*cos(q2)*sin(q1)]
          [        sin(q2),          cos(q2),        0, l0 + l1 + l2*sin(q2)]
          [              0,                0,        0,                    1]];

% Joint 4
H0_{4} = [[-sin(q2 + q3)*cos(q1), -sin(q1), -cos(q2 + q3)*cos(q1), -cos(q1)*(l3*sin(q2 + q3) - l2*cos(q2))]
          [-sin(q2 + q3)*sin(q1),  cos(q1), -cos(q2 + q3)*sin(q1), -sin(q1)*(l3*sin(q2 + q3) - l2*cos(q2))]
          [         cos(q2 + q3),        0,         -sin(q2 + q3),  l0 + l1 + l3*cos(q2 + q3) + l2*sin(q2)]
          [                    0,        0,                     0,                                       1]];

H0_M = cell(1, number_of_joint);
% Motor 1, attached to link 1
% d=-0.0509;theta=-sym(pi)/4;a=0.007;alpha=0;
H1_M1 = [[ 0.7071, 0.7071,      0,  0.0049]
         [-0.7071, 0.7071,      0, -0.0049]
         [      0,      0, 1.0000, -0.0509]
         [      0,      0,      0,  1.0000]];
H0_M{1} = H0_{1}*H1_M1;

% Motor 2, attached to link 1
% d=0.053;theta=q1;a=0;alpha=sym(pi)/2;
H1_M2 = [[cos(q1), 0,  sin(q1),     0]
         [sin(q1), 0, -cos(q1),     0]
         [      0, 1,        0, 0.053]
         [      0, 0,        0,     1]];
H0_M{2} = H0_{1}*H1_M2;

% Motor 3, attached to link 1
% d=0.053;theta=q1;a=0;alpha=sym(pi)/2;
H1_M3 = [[cos(q1), 0,  sin(q1),     0]
         [sin(q1), 0, -cos(q1),     0]
         [      0, 1,        0, 0.053]
         [      0, 0,        0,     1]];
H0_M{3} = H0_{1}*H1_M3;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Position of centers of mass of the links with respect to frame 0
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
Pl0_ = cell(1, number_of_joint);

% Pl0_1 = H0_1*Pl1_1
temp = H0_{1}*[0
               0
               0.053
               1];
Pl0_{1} = temp(1:3,1);

% Pl0_2 = H0_2*Pl2_2
temp = H0_{2}*[0.1*cos(q2)
               0.1*sin(q2)
               0
               1];
Pl0_{2} = temp(1:3,1);

% Pl0_3 = H0_3*Pl3_3
temp = H0_{3}*[-0.0155*cos(q3)
               -0.0155*sin(q3)
                0
                1];
Pl0_{3} = temp(1:3,1);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Position of centers of mass of the motors with respect to frame 0
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
Pm0_ = cell(1, number_of_joint);

% Pm0_1 = H0_1*Pm1_1
temp = H0_{1}*[-0.0018
               -0.0018
               -0.0485
               1];
Pm0_{1} = temp(1:3,1);

% Pm0_2 = H0_1*Pm1_2
temp = H0_{1}*[ 0.0645*sin(q1)
               -0.0645*cos(q1)
                0.053
                1];
Pm0_{2} = temp(1:3,1);

% Pm0_3 = H0_1*Pm3_3
temp = H0_{1}*[-0.0645*sin(q1)
                0.0645*cos(q1)
                0.053
                1];
Pm0_{3} = temp(1:3,1);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Position of origin of frame i
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Position of origin of frame i with respect to frame 0 represented in frame 0
PO0_ = cell(1, number_of_joint+1);
for i=1:(number_of_joint+1)
    PO0_{i} = H0_{i}(1:3,4);
end