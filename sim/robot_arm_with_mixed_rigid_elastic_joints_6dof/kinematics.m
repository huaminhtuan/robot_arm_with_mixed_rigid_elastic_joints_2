%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% This function is used for calculating kinematics of the robot
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

function [pos, ori] = kinematics(q_k)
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
    
    % H4_5 = [[cos(q4), 0,  sin(q4),  0]
    %         [sin(q4), 0, -cos(q4),  0]
    %         [      0, 1,        0, l4]
    %         [      0, 0,        0,  1]];
    
    % H5_6 = [[-sin(q5), 0, cos(q5), 0]
    %         [ cos(q5), 0, sin(q5), 0]
    %         [       0, 1,       0, 0]
    %         [       0, 0,       0, 1]];
    
    % H6_7 = [[cos(q6), -sin(q6), 0, l5*cos(q6)]
    %         [sin(q6),  cos(q6), 0, l5*sin(q6)]
    %         [      0,        0, 1,          0]
    %         [      0,        0, 0,          1]];

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Assign the angular variables
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Number of joints
    config_set_number_of_joints;

    % Load system parameters
    config_system_parameters;

    % Check size of input vectors
    sz = size(q_k);
    if (sz(1)~=number_of_joint) || (sz(2)~=1)
        error("size of the q vector not matched");
        return;
    end

    q1 = q_k(1);
    q2 = q_k(2);
    q3 = q_k(3);
    q4 = q_k(4);
    q5 = q_k(5);
    q6 = q_k(6);

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Homogeneous matrices
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % End effector
    H0_ee = [[  sin(q6)*(cos(q4)*sin(q1) - sin(q4)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) + cos(q6)*(sin(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) - cos(q5)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))), cos(q6)*(cos(q4)*sin(q1) - sin(q4)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) - sin(q6)*(sin(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) - cos(q5)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))), - cos(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) - sin(q5)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)), l2*cos(q1)*cos(q2) - l4*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)) + l5*sin(q6)*(cos(q4)*sin(q1) - sin(q4)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) + l5*cos(q6)*(sin(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) - cos(q5)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))) - l3*cos(q1)*cos(q2)*sin(q3) - l3*cos(q1)*cos(q3)*sin(q2)]
             [- sin(q6)*(cos(q1)*cos(q4) + sin(q4)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - cos(q6)*(sin(q5)*(cos(q1)*sin(q4) - cos(q4)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - cos(q5)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))), sin(q6)*(sin(q5)*(cos(q1)*sin(q4) - cos(q4)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - cos(q5)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) - cos(q6)*(cos(q1)*cos(q4) + sin(q4)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))),   cos(q5)*(cos(q1)*sin(q4) - cos(q4)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) + sin(q5)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)), l4*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) + l2*cos(q2)*sin(q1) - l5*sin(q6)*(cos(q1)*cos(q4) + sin(q4)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - l5*cos(q6)*(sin(q5)*(cos(q1)*sin(q4) - cos(q4)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - cos(q5)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) - l3*cos(q2)*sin(q1)*sin(q3) - l3*cos(q3)*sin(q1)*sin(q2)]
             [                                                                                                                                                               cos(q2 + q3)*sin(q4)*sin(q6) - cos(q6)*(sin(q2 + q3)*cos(q5) + cos(q2 + q3)*cos(q4)*sin(q5)),                                                                                                                                                              sin(q6)*(sin(q2 + q3)*cos(q5) + cos(q2 + q3)*cos(q4)*sin(q5)) + cos(q2 + q3)*cos(q6)*sin(q4),                                                                                                     cos(q2 + q3)*cos(q4)*cos(q5) - sin(q2 + q3)*sin(q5),                                                                                                                                                  l0 + l1 + l3*cos(q2 + q3) - l4*sin(q2 + q3) + l2*sin(q2) - (l5*cos(q2 + q3)*cos(q4 + q6))/2 + (l5*cos(q4 - q6)*cos(q2 + q3))/2 - l5*sin(q2 + q3)*cos(q5)*cos(q6) + (l5*sin(q4 - q5)*cos(q2 + q3)*cos(q6))/2 - (l5*cos(q2 + q3)*sin(q4 + q5)*cos(q6))/2]
             [                                                                                                                                                                                                                                                          0,                                                                                                                                                                                                                                                         0,                                                                                                                                                       0,                                                                                                                                                                                                                                                                                                                                                                                                       1]];
    
    pos = H0_ee(1:3,4);
    ori = H0_ee(1:3,1:3);
end