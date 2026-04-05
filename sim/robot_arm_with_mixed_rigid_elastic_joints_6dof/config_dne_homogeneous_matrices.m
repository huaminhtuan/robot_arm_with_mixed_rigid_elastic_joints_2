H0_ = cell(1, number_of_joint+1);
% Joint 1
H0_{1} = [[1, 0, 0,  0]
          [0, 1, 0,  0]
          [0, 0, 1, l0]
          [0, 0, 0,  1]];

% Joint 2
H0_{2} = [[cos(q_k(1)), 0,  sin(q_k(1)),       0]
          [sin(q_k(1)), 0, -cos(q_k(1)),       0]
          [          0, 1,            0, l0 + l1]
          [          0, 0,            0,       1]];

% Joint 3
H0_{3} = [[cos(q_k(1))*cos(q_k(2)), -cos(q_k(1))*sin(q_k(2)),  sin(q_k(1)), l2*cos(q_k(1))*cos(q_k(2))]
          [cos(q_k(2))*sin(q_k(1)), -sin(q_k(1))*sin(q_k(2)), -cos(q_k(1)), l2*cos(q_k(2))*sin(q_k(1))]
          [            sin(q_k(2)),              cos(q_k(2)),            0,   l0 + l1 + l2*sin(q_k(2))]
          [                      0,                        0,            0,                          1]];

% Joint 4
H0_{4} = [[-sin(q_k(2) + q_k(3))*cos(q_k(1)), -sin(q_k(1)), -cos(q_k(2) + q_k(3))*cos(q_k(1)), -cos(q_k(1))*(l3*sin(q_k(2) + q_k(3)) - l2*cos(q_k(2)))]
          [-sin(q_k(2) + q_k(3))*sin(q_k(1)),  cos(q_k(1)), -cos(q_k(2) + q_k(3))*sin(q_k(1)), -sin(q_k(1))*(l3*sin(q_k(2) + q_k(3)) - l2*cos(q_k(2)))]
          [             cos(q_k(2) + q_k(3)),            0,             -sin(q_k(2) + q_k(3)),      l0 + l1 + l3*cos(q_k(2) + q_k(3)) + l2*sin(q_k(2))]
          [                                0,            0,                                 0,                                                       1]];

% Joint 5
H0_{5} = [[- sin(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2))), -cos(q_k(2) + q_k(3))*cos(q_k(1)),  cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2))), -cos(q_k(1))*(l4*cos(q_k(2) + q_k(3)) + l3*sin(q_k(2) + q_k(3)) - l2*cos(q_k(2)))]
          [  cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2))), -cos(q_k(2) + q_k(3))*sin(q_k(1)), -cos(q_k(1))*cos(q_k(4)) - sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2))), -sin(q_k(1))*(l4*cos(q_k(2) + q_k(3)) + l3*sin(q_k(2) + q_k(3)) - l2*cos(q_k(2)))]
          [                                                                                   cos(q_k(2) + q_k(3))*cos(q_k(4)),             -sin(q_k(2) + q_k(3)),                                                                                   cos(q_k(2) + q_k(3))*sin(q_k(4)),      l0 + l1 + l3*cos(q_k(2) + q_k(3)) - l4*sin(q_k(2) + q_k(3)) + l2*sin(q_k(2))]
          [                                                                                                                  0,                                 0,                                                                                                                  0,                                                                                 1]];

% Joint 6
H0_{6} = [[sin(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3))),  cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2))), -cos(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - sin(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3))), -cos(q_k(1))*(l4*cos(q_k(2) + q_k(3)) + l3*sin(q_k(2) + q_k(3)) - l2*cos(q_k(2)))]
          [cos(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1))) - sin(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))), -cos(q_k(1))*cos(q_k(4)) - sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2))),  cos(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) + sin(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1))), -sin(q_k(1))*(l4*cos(q_k(2) + q_k(3)) + l3*sin(q_k(2) + q_k(3)) - l2*cos(q_k(2)))]
          [                                                                                                                                         -sin(q_k(2) + q_k(3))*cos(q_k(5)) - cos(q_k(2) + q_k(3))*cos(q_k(4))*sin(q_k(5)),                                                                                   cos(q_k(2) + q_k(3))*sin(q_k(4)),                                                                                                                                            cos(q_k(2) + q_k(3))*cos(q_k(4))*cos(q_k(5)) - sin(q_k(2) + q_k(3))*sin(q_k(5)),      l0 + l1 + l3*cos(q_k(2) + q_k(3)) - l4*sin(q_k(2) + q_k(3)) + l2*sin(q_k(2))]
          [                                                                                                                                                                                                                        0,                                                                                                                  0,                                                                                                                                                                                                                          0,                                                                                 1]];

% End effector
H0_{7} = [[  sin(q_k(6))*(cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) + cos(q_k(6))*(sin(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))), cos(q_k(6))*(cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - sin(q_k(6))*(sin(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))), - cos(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - sin(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3))), l2*cos(q_k(1))*cos(q_k(2)) - l4*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3))) + l5*sin(q_k(6))*(cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) + l5*cos(q_k(6))*(sin(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))) - l3*cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) - l3*cos(q_k(1))*cos(q_k(3))*sin(q_k(2))]
          [- sin(q_k(6))*(cos(q_k(1))*cos(q_k(4)) + sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(6))*(sin(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))), sin(q_k(6))*(sin(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))) - cos(q_k(6))*(cos(q_k(1))*cos(q_k(4)) + sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))),   cos(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) + sin(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1))), l4*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1))) + l2*cos(q_k(2))*sin(q_k(1)) - l5*sin(q_k(6))*(cos(q_k(1))*cos(q_k(4)) + sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - l5*cos(q_k(6))*(sin(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))) - l3*cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) - l3*cos(q_k(3))*sin(q_k(1))*sin(q_k(2))]
          [                                                                                                                                                                                                                               cos(q_k(2) + q_k(3))*sin(q_k(4))*sin(q_k(6)) - cos(q_k(6))*(sin(q_k(2) + q_k(3))*cos(q_k(5)) + cos(q_k(2) + q_k(3))*cos(q_k(4))*sin(q_k(5))),                                                                                                                                                   sin(q_k(6))*(sin(q_k(2) + q_k(3))*cos(q_k(5)) + cos(q_k(2) + q_k(3))*cos(q_k(4))*sin(q_k(5))) + cos(q_k(2) + q_k(3))*cos(q_k(6))*sin(q_k(4)),                                                                                                     cos(q_k(2) + q_k(3))*cos(q_k(4))*cos(q_k(5)) - sin(q_k(2) + q_k(3))*sin(q_k(5)),                                                                                                                                                  l0 + l1 + l3*cos(q_k(2) + q_k(3)) - l4*sin(q_k(2) + q_k(3)) + l2*sin(q_k(2)) - (l5*cos(q_k(2) + q_k(3))*cos(q_k(4) + q_k(6)))/2 + (l5*cos(q_k(4) - q_k(6))*cos(q_k(2) + q_k(3)))/2 - l5*sin(q_k(2) + q_k(3))*cos(q_k(5))*cos(q_k(6)) + (l5*sin(q_k(4) - q_k(5))*cos(q_k(2) + q_k(3))*cos(q_k(6)))/2 - (l5*cos(q_k(2) + q_k(3))*sin(q_k(4) + q_k(5))*cos(q_k(6)))/2]
          [                                                                                                                                                                                                                                                                                                                                                                          0,                                                                                                                                                                                                                                              0,                                                                                                                                                       0,                                                                                                                                                                                                                                                                                                                                                                                                       1]];

H0_M = cell(1, number_of_joint);
% Motor 1, attached to link 1
% d=-0.0509;theta=-sym(pi)/4;a=0.007;alpha=0;
H1_M1 = [[ 0.7071, 0.7071,      0,  0.0049]
         [-0.7071, 0.7071,      0, -0.0049]
         [      0,      0, 1.0000, -0.0509]
         [      0,      0,      0,  1.0000]];
H0_M{1} = H0_{1}*H1_M1;

% Motor 2, attached to link 1
% d=0.053;theta=q_k(1);a=0;alpha=sym(pi)/2;
H1_M2 = [[cos(q_k(1)), 0,  sin(q_k(1)),     0]
         [sin(q_k(1)), 0, -cos(q_k(1)),     0]
         [          0, 1,            0, 0.053]
         [          0, 0,            0,     1]];
H0_M{2} = H0_{1}*H1_M2;

% Motor 3, attached to link 1
% d=0.053;theta=q_k(1);a=0;alpha=sym(pi)/2;
H1_M3 = [[cos(q_k(1)), 0,  sin(q_k(1)),     0]
         [sin(q_k(1)), 0, -cos(q_k(1)),     0]
         [          0, 1,            0, 0.053]
         [          0, 0,            0,     1]];
H0_M{3} = H0_{1}*H1_M3;

% Motor 4, attached to link 3
H0_M{4} = H0_{4};

% Motor 5, attached to link 4
H5_M5 = [[1 0 0      0]
         [0 1 0 -0.035]
         [0 0 1      0]
         [0 0 0      1]];
H0_M{5} = H0_{5}*H5_M5;

% Motor 6, attached to link 6
H6_M6 = [[cos(q_k(6)), -sin(q_k(6)), 0, 0.035*cos(q_k(6))]
         [sin(q_k(6)),  cos(q_k(6)), 0, 0.035*sin(q_k(6))]
         [          0,            0, 1,                 0]
         [          0,            0, 0,                 1]];
H0_M{6} = H0_{6}*H6_M6;
