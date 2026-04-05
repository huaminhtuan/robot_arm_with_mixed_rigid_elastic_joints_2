function [v_control, thetad_k, qd_k, qddot_k, qddotdot_k, was_inside_the_ball_return, controller_return,...
          collision_point_return, pd_k] =...
    controller_cartesian_space_control_and_joint_space_control(...
    q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
    is_collision_detected, pd_k, pddot_k, pddotdot_k, t_k)

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % System parameters
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Number of joints
    config_set_number_of_joints;
    config_soft_joints;

    % Load system parameters
    estimate_system_parameters;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % 
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    persistent t_k_1 pe_k_1 pedot_k_1 pedotdot_k_1 pd_k_1 pddot_k_1 pddotdot_k_1...
        qd qd_k_1 qddot_k_1 qddotdot_k_1 was_inside_the_ball is_collision_detected_k_1 collision_point controller;
    if isempty(t_k_1)
        t_k_1 = 0;

        qd = zeros(6,1);
        qd_k_1 = q_k;
        qddot_k_1 = qdot_k;
        qddotdot_k_1 = qdotdot_k;
        was_inside_the_ball = false;
        is_collision_detected_k_1 = false;
        collision_point = zeros(3,1);
        controller = 1; % 1: cartesian space, 2: joint space
    end

    delta_t = t_k - t_k_1;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Substitution
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    H0_ee = [[  sin(q_k(6))*(cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) + cos(q_k(6))*(sin(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))), cos(q_k(6))*(cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - sin(q_k(6))*(sin(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))), - cos(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - sin(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3))), l2*cos(q_k(1))*cos(q_k(2)) - l4*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3))) + l5*sin(q_k(6))*(cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) + l5*cos(q_k(6))*(sin(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))) - l3*cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) - l3*cos(q_k(1))*cos(q_k(3))*sin(q_k(2))]
             [- sin(q_k(6))*(cos(q_k(1))*cos(q_k(4)) + sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(6))*(sin(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))), sin(q_k(6))*(sin(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))) - cos(q_k(6))*(cos(q_k(1))*cos(q_k(4)) + sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))),   cos(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) + sin(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1))), l4*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1))) + l2*cos(q_k(2))*sin(q_k(1)) - l5*sin(q_k(6))*(cos(q_k(1))*cos(q_k(4)) + sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - l5*cos(q_k(6))*(sin(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))) - l3*cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) - l3*cos(q_k(3))*sin(q_k(1))*sin(q_k(2))]
             [                                                                                                                                                               cos(q_k(2) + q_k(3))*sin(q_k(4))*sin(q_k(6)) - cos(q_k(6))*(sin(q_k(2) + q_k(3))*cos(q_k(5)) + cos(q_k(2) + q_k(3))*cos(q_k(4))*sin(q_k(5))),                                                                                                                                                              sin(q_k(6))*(sin(q_k(2) + q_k(3))*cos(q_k(5)) + cos(q_k(2) + q_k(3))*cos(q_k(4))*sin(q_k(5))) + cos(q_k(2) + q_k(3))*cos(q_k(6))*sin(q_k(4)),                                                                                                     cos(q_k(2) + q_k(3))*cos(q_k(4))*cos(q_k(5)) - sin(q_k(2) + q_k(3))*sin(q_k(5)),                                                                                                                                                  l0 + l1 + l3*cos(q_k(2) + q_k(3)) - l4*sin(q_k(2) + q_k(3)) + l2*sin(q_k(2)) - (l5*cos(q_k(2) + q_k(3))*cos(q_k(4) + q_k(6)))/2 + (l5*cos(q_k(4) - q_k(6))*cos(q_k(2) + q_k(3)))/2 - l5*sin(q_k(2) + q_k(3))*cos(q_k(5))*cos(q_k(6)) + (l5*sin(q_k(4) - q_k(5))*cos(q_k(2) + q_k(3))*cos(q_k(6)))/2 - (l5*cos(q_k(2) + q_k(3))*sin(q_k(4) + q_k(5))*cos(q_k(6)))/2]
             [                                                                                                                                                                                                                                                          0,                                                                                                                                                                                                                                                         0,                                                                                                                                                       0,                                                                                                                                                                                                                                                                                                                                                                                                       1]];

    Jve0 = [[(11*sin(q_k(6))*(cos(q_k(1))*cos(q_k(4)) + sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))))/250 - (cos(q_k(2))*sin(q_k(1)))/5 + (11*cos(q_k(6))*(sin(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))))/250 - (381*sin(q_k(1))*sin(q_k(2))*sin(q_k(3)))/2000 + (381*cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))/2000 + (67*cos(q_k(2))*sin(q_k(1))*sin(q_k(3)))/2500 + (67*cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))/2500, (11*cos(q_k(6))*(cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2))) + cos(q_k(4))*sin(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))))/250 - (cos(q_k(1))*sin(q_k(2)))/5 - (11*sin(q_k(4))*sin(q_k(6))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3))))/250 - (67*cos(q_k(1))*cos(q_k(2))*cos(q_k(3)))/2500 + (381*cos(q_k(1))*cos(q_k(2))*sin(q_k(3)))/2000 + (381*cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))/2000 + (67*cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))/2500, (cos(q_k(1))*(1905*cos(q_k(2))*sin(q_k(3)) - 268*cos(q_k(2))*cos(q_k(3)) + 1905*cos(q_k(3))*sin(q_k(2)) + 268*sin(q_k(2))*sin(q_k(3)) + 440*sin(q_k(2) + q_k(3))*cos(q_k(5))*cos(q_k(6)) - 440*cos(q_k(2) + q_k(3))*sin(q_k(4))*sin(q_k(6)) + 440*cos(q_k(2) + q_k(3))*cos(q_k(4))*cos(q_k(6))*sin(q_k(5))))/10000, (11*cos(q_k(6))*sin(q_k(5))*(cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))))/250 - (11*sin(q_k(6))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))))/250,   (11*cos(q_k(6))*sin(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3))))/250 + (11*cos(q_k(5))*cos(q_k(6))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))))/250, (11*cos(q_k(6))*(cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))))/250 - (11*sin(q_k(6))*(sin(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))))/250]
            [(cos(q_k(1))*cos(q_k(2)))/5 + (11*sin(q_k(6))*(cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))))/250 + (11*cos(q_k(6))*(sin(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))))/250 - (381*cos(q_k(1))*cos(q_k(2))*cos(q_k(3)))/2000 - (67*cos(q_k(1))*cos(q_k(2))*sin(q_k(3)))/2500 - (67*cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))/2500 + (381*cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))/2000, (11*cos(q_k(6))*(cos(q_k(5))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2))) - cos(q_k(4))*sin(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))))/250 - (sin(q_k(1))*sin(q_k(2)))/5 + (67*sin(q_k(1))*sin(q_k(2))*sin(q_k(3)))/2500 + (11*sin(q_k(4))*sin(q_k(6))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1))))/250 - (67*cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))/2500 + (381*cos(q_k(2))*sin(q_k(1))*sin(q_k(3)))/2000 + (381*cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))/2000, (sin(q_k(1))*(1905*cos(q_k(2))*sin(q_k(3)) - 268*cos(q_k(2))*cos(q_k(3)) + 1905*cos(q_k(3))*sin(q_k(2)) + 268*sin(q_k(2))*sin(q_k(3)) + 440*sin(q_k(2) + q_k(3))*cos(q_k(5))*cos(q_k(6)) - 440*cos(q_k(2) + q_k(3))*sin(q_k(4))*sin(q_k(6)) + 440*cos(q_k(2) + q_k(3))*cos(q_k(4))*cos(q_k(6))*sin(q_k(5))))/10000, (11*sin(q_k(6))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))))/250 - (11*cos(q_k(6))*sin(q_k(5))*(cos(q_k(1))*cos(q_k(4)) + sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))))/250, - (11*cos(q_k(5))*cos(q_k(6))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))))/250 - (11*cos(q_k(6))*sin(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1))))/250, (11*sin(q_k(6))*(sin(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))))/250 - (11*cos(q_k(6))*(cos(q_k(1))*cos(q_k(4)) + sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))))/250]
            [                                                                                                                                                                                                                                                                                                                                                                                                                                                  0,                                                                                                                                    cos(q_k(2))/5 - (67*sin(q_k(2) + q_k(3)))/2500 - (381*cos(q_k(2) + q_k(3)))/2000 - (11*cos(q_k(4) - q_k(6))*sin(q_k(2) + q_k(3)))/500 + (11*cos(q_k(4) + q_k(6))*sin(q_k(2) + q_k(3)))/500 + (11*sin(q_k(2) + q_k(3))*sin(q_k(4) + q_k(5))*cos(q_k(6)))/500 - (11*cos(q_k(2) + q_k(3))*cos(q_k(5))*cos(q_k(6)))/250 - (11*sin(q_k(4) - q_k(5))*sin(q_k(2) + q_k(3))*cos(q_k(6)))/500,                                           (11*sin(q_k(2) + q_k(3))*cos(q_k(4))*cos(q_k(6))*sin(q_k(5)))/250 - (67*sin(q_k(2) + q_k(3)))/2500 - (11*cos(q_k(2) + q_k(3))*cos(q_k(5))*cos(q_k(6)))/250 - (11*sin(q_k(2) + q_k(3))*sin(q_k(4))*sin(q_k(6)))/250 - (381*cos(q_k(2) + q_k(3)))/2000,                                                                                                                                           (11*cos(q_k(2) + q_k(3))*(cos(q_k(4))*sin(q_k(6)) + cos(q_k(6))*sin(q_k(4))*sin(q_k(5))))/250,                                                                                                                    (11*cos(q_k(6))*(sin(q_k(2) + q_k(3))*sin(q_k(5)) - cos(q_k(2) + q_k(3))*cos(q_k(4))*cos(q_k(5))))/250,                                                                                                                                               (11*cos(q_k(2) + q_k(3))*cos(q_k(6))*sin(q_k(4)))/250 + (11*sin(q_k(2) + q_k(3))*cos(q_k(5))*sin(q_k(6)))/250 + (11*cos(q_k(2) + q_k(3))*cos(q_k(4))*sin(q_k(5))*sin(q_k(6)))/250]];

    Jwe0 = [[0,  sin(q_k(1)),  sin(q_k(1)), -cos(q_k(2) + q_k(3))*cos(q_k(1)),   cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2))), - cos(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - sin(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))]
            [0, -cos(q_k(1)), -cos(q_k(1)), -cos(q_k(2) + q_k(3))*sin(q_k(1)), - cos(q_k(1))*cos(q_k(4)) - sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2))),   cos(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) + sin(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))]
            [1,        0,        0,         -sin(q_k(2) + q_k(3)),                                                            cos(q_k(2) + q_k(3))*sin(q_k(4)),                                                                                                     cos(q_k(2) + q_k(3))*cos(q_k(4))*cos(q_k(5)) - sin(q_k(2) + q_k(3))*sin(q_k(5))]];

    Je = Jve0;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Choosing the controller
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Position
    pe_k = H0_ee(1:3,end);
    if isempty(pe_k_1)
        pe_k_1 = pe_k;
        pedot_k_1 = zeros(3,1);
        pedotdot_k_1 = zeros(3,1);
        pd_k_1 = pd_k;
        pddot_k_1 = pddot_k;
        pddotdot_k_1 = pddotdot_k;
    end

    if t_k>0
        if t_k ~= t_k_1
            pedot_k = (pe_k - pe_k_1)./delta_t;
            pedotdot_k = (pedot_k - pedot_k_1)./delta_t;
        else
            pedot_k = pedot_k_1;
            pedotdot_k = pedotdot_k_1;
        end
    else
        pedot_k = zeros(3,1);
        pedotdot_k = zeros(3,1);
    end

    % Choosing the controller
    if is_collision_detected
        if ~is_collision_detected_k_1 % first time
            collision_point = pe_k;
        end
        pd_k = 0.9*pd_k_1 + 0.1*collision_point;
        if t_k ~= t_k_1
            pddot_k = (pd_k - pd_k_1)./delta_t;
            pddotdot_k = (pddot_k - pddot_k_1)./delta_t;
        else
            pddot_k = pddot_k_1;
            pddotdot_k = pddotdot_k_1;
        end
    end
    norm_ep = norm((pe_k-pd_k), 2);

    if norm_ep>0.03
        if was_inside_the_ball
            was_inside_the_ball = false;
        end
        controller = 1;
    elseif norm_ep<0.018
        if ~was_inside_the_ball
            was_inside_the_ball = true;
            q_i_1 = q_k;
            for i=1:500
                Jve0 = [[(11*sin(q_i_1(6))*(cos(q_i_1(1))*cos(q_i_1(4)) + sin(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))))/250 - (cos(q_i_1(2))*sin(q_i_1(1)))/5 + (11*cos(q_i_1(6))*(sin(q_i_1(5))*(cos(q_i_1(1))*sin(q_i_1(4)) - cos(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))) - cos(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)) - cos(q_i_1(2))*cos(q_i_1(3))*sin(q_i_1(1)))))/250 - (381*sin(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)))/2000 + (381*cos(q_i_1(2))*cos(q_i_1(3))*sin(q_i_1(1)))/2000 + (67*cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)))/2500 + (67*cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))/2500, (11*cos(q_i_1(6))*(cos(q_i_1(5))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2))) + cos(q_i_1(4))*sin(q_i_1(5))*(cos(q_i_1(1))*cos(q_i_1(2))*cos(q_i_1(3)) - cos(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)))))/250 - (cos(q_i_1(1))*sin(q_i_1(2)))/5 - (11*sin(q_i_1(4))*sin(q_i_1(6))*(cos(q_i_1(1))*cos(q_i_1(2))*cos(q_i_1(3)) - cos(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3))))/250 - (67*cos(q_i_1(1))*cos(q_i_1(2))*cos(q_i_1(3)))/2500 + (381*cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)))/2000 + (381*cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))/2000 + (67*cos(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)))/2500, (cos(q_i_1(1))*(1905*cos(q_i_1(2))*sin(q_i_1(3)) - 268*cos(q_i_1(2))*cos(q_i_1(3)) + 1905*cos(q_i_1(3))*sin(q_i_1(2)) + 268*sin(q_i_1(2))*sin(q_i_1(3)) + 440*sin(q_i_1(2) + q_i_1(3))*cos(q_i_1(5))*cos(q_i_1(6)) - 440*cos(q_i_1(2) + q_i_1(3))*sin(q_i_1(4))*sin(q_i_1(6)) + 440*cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(4))*cos(q_i_1(6))*sin(q_i_1(5))))/10000, (11*cos(q_i_1(6))*sin(q_i_1(5))*(cos(q_i_1(4))*sin(q_i_1(1)) - sin(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))))/250 - (11*sin(q_i_1(6))*(sin(q_i_1(1))*sin(q_i_1(4)) + cos(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))))/250,   (11*cos(q_i_1(6))*sin(q_i_1(5))*(cos(q_i_1(1))*cos(q_i_1(2))*cos(q_i_1(3)) - cos(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3))))/250 + (11*cos(q_i_1(5))*cos(q_i_1(6))*(sin(q_i_1(1))*sin(q_i_1(4)) + cos(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))))/250, (11*cos(q_i_1(6))*(cos(q_i_1(4))*sin(q_i_1(1)) - sin(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))))/250 - (11*sin(q_i_1(6))*(sin(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(4)) + cos(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))) - cos(q_i_1(5))*(cos(q_i_1(1))*cos(q_i_1(2))*cos(q_i_1(3)) - cos(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)))))/250]
                        [(cos(q_i_1(1))*cos(q_i_1(2)))/5 + (11*sin(q_i_1(6))*(cos(q_i_1(4))*sin(q_i_1(1)) - sin(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))))/250 + (11*cos(q_i_1(6))*(sin(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(4)) + cos(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))) - cos(q_i_1(5))*(cos(q_i_1(1))*cos(q_i_1(2))*cos(q_i_1(3)) - cos(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)))))/250 - (381*cos(q_i_1(1))*cos(q_i_1(2))*cos(q_i_1(3)))/2000 - (67*cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)))/2500 - (67*cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))/2500 + (381*cos(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)))/2000, (11*cos(q_i_1(6))*(cos(q_i_1(5))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2))) - cos(q_i_1(4))*sin(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)) - cos(q_i_1(2))*cos(q_i_1(3))*sin(q_i_1(1)))))/250 - (sin(q_i_1(1))*sin(q_i_1(2)))/5 + (67*sin(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)))/2500 + (11*sin(q_i_1(4))*sin(q_i_1(6))*(sin(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)) - cos(q_i_1(2))*cos(q_i_1(3))*sin(q_i_1(1))))/250 - (67*cos(q_i_1(2))*cos(q_i_1(3))*sin(q_i_1(1)))/2500 + (381*cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)))/2000 + (381*cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))/2000, (sin(q_i_1(1))*(1905*cos(q_i_1(2))*sin(q_i_1(3)) - 268*cos(q_i_1(2))*cos(q_i_1(3)) + 1905*cos(q_i_1(3))*sin(q_i_1(2)) + 268*sin(q_i_1(2))*sin(q_i_1(3)) + 440*sin(q_i_1(2) + q_i_1(3))*cos(q_i_1(5))*cos(q_i_1(6)) - 440*cos(q_i_1(2) + q_i_1(3))*sin(q_i_1(4))*sin(q_i_1(6)) + 440*cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(4))*cos(q_i_1(6))*sin(q_i_1(5))))/10000, (11*sin(q_i_1(6))*(cos(q_i_1(1))*sin(q_i_1(4)) - cos(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))))/250 - (11*cos(q_i_1(6))*sin(q_i_1(5))*(cos(q_i_1(1))*cos(q_i_1(4)) + sin(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))))/250, - (11*cos(q_i_1(5))*cos(q_i_1(6))*(cos(q_i_1(1))*sin(q_i_1(4)) - cos(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))))/250 - (11*cos(q_i_1(6))*sin(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)) - cos(q_i_1(2))*cos(q_i_1(3))*sin(q_i_1(1))))/250, (11*sin(q_i_1(6))*(sin(q_i_1(5))*(cos(q_i_1(1))*sin(q_i_1(4)) - cos(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))) - cos(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)) - cos(q_i_1(2))*cos(q_i_1(3))*sin(q_i_1(1)))))/250 - (11*cos(q_i_1(6))*(cos(q_i_1(1))*cos(q_i_1(4)) + sin(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))))/250]
                        [                                                                                                                                                                                                                                                                                                                                                                                                                                                  0,                                                                                                                                    cos(q_i_1(2))/5 - (67*sin(q_i_1(2) + q_i_1(3)))/2500 - (381*cos(q_i_1(2) + q_i_1(3)))/2000 - (11*cos(q_i_1(4) - q_i_1(6))*sin(q_i_1(2) + q_i_1(3)))/500 + (11*cos(q_i_1(4) + q_i_1(6))*sin(q_i_1(2) + q_i_1(3)))/500 + (11*sin(q_i_1(2) + q_i_1(3))*sin(q_i_1(4) + q_i_1(5))*cos(q_i_1(6)))/500 - (11*cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(5))*cos(q_i_1(6)))/250 - (11*sin(q_i_1(4) - q_i_1(5))*sin(q_i_1(2) + q_i_1(3))*cos(q_i_1(6)))/500,                                           (11*sin(q_i_1(2) + q_i_1(3))*cos(q_i_1(4))*cos(q_i_1(6))*sin(q_i_1(5)))/250 - (67*sin(q_i_1(2) + q_i_1(3)))/2500 - (11*cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(5))*cos(q_i_1(6)))/250 - (11*sin(q_i_1(2) + q_i_1(3))*sin(q_i_1(4))*sin(q_i_1(6)))/250 - (381*cos(q_i_1(2) + q_i_1(3)))/2000,                                                                                                                                           (11*cos(q_i_1(2) + q_i_1(3))*(cos(q_i_1(4))*sin(q_i_1(6)) + cos(q_i_1(6))*sin(q_i_1(4))*sin(q_i_1(5))))/250,                                                                                                                    (11*cos(q_i_1(6))*(sin(q_i_1(2) + q_i_1(3))*sin(q_i_1(5)) - cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(4))*cos(q_i_1(5))))/250,                                                                                                                                               (11*cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(6))*sin(q_i_1(4)))/250 + (11*sin(q_i_1(2) + q_i_1(3))*cos(q_i_1(5))*sin(q_i_1(6)))/250 + (11*cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(4))*sin(q_i_1(5))*sin(q_i_1(6)))/250]];
            
                H0_ee = [[  sin(q_i_1(6))*(cos(q_i_1(4))*sin(q_i_1(1)) - sin(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))) + cos(q_i_1(6))*(sin(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(4)) + cos(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))) - cos(q_i_1(5))*(cos(q_i_1(1))*cos(q_i_1(2))*cos(q_i_1(3)) - cos(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)))), cos(q_i_1(6))*(cos(q_i_1(4))*sin(q_i_1(1)) - sin(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))) - sin(q_i_1(6))*(sin(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(4)) + cos(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))) - cos(q_i_1(5))*(cos(q_i_1(1))*cos(q_i_1(2))*cos(q_i_1(3)) - cos(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)))), - cos(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(4)) + cos(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))) - sin(q_i_1(5))*(cos(q_i_1(1))*cos(q_i_1(2))*cos(q_i_1(3)) - cos(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3))), l2*cos(q_i_1(1))*cos(q_i_1(2)) - l4*(cos(q_i_1(1))*cos(q_i_1(2))*cos(q_i_1(3)) - cos(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3))) + l5*sin(q_i_1(6))*(cos(q_i_1(4))*sin(q_i_1(1)) - sin(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))) + l5*cos(q_i_1(6))*(sin(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(4)) + cos(q_i_1(4))*(cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) + cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2)))) - cos(q_i_1(5))*(cos(q_i_1(1))*cos(q_i_1(2))*cos(q_i_1(3)) - cos(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)))) - l3*cos(q_i_1(1))*cos(q_i_1(2))*sin(q_i_1(3)) - l3*cos(q_i_1(1))*cos(q_i_1(3))*sin(q_i_1(2))]
                         [- sin(q_i_1(6))*(cos(q_i_1(1))*cos(q_i_1(4)) + sin(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))) - cos(q_i_1(6))*(sin(q_i_1(5))*(cos(q_i_1(1))*sin(q_i_1(4)) - cos(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))) - cos(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)) - cos(q_i_1(2))*cos(q_i_1(3))*sin(q_i_1(1)))), sin(q_i_1(6))*(sin(q_i_1(5))*(cos(q_i_1(1))*sin(q_i_1(4)) - cos(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))) - cos(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)) - cos(q_i_1(2))*cos(q_i_1(3))*sin(q_i_1(1)))) - cos(q_i_1(6))*(cos(q_i_1(1))*cos(q_i_1(4)) + sin(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))),   cos(q_i_1(5))*(cos(q_i_1(1))*sin(q_i_1(4)) - cos(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))) + sin(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)) - cos(q_i_1(2))*cos(q_i_1(3))*sin(q_i_1(1))), l4*(sin(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)) - cos(q_i_1(2))*cos(q_i_1(3))*sin(q_i_1(1))) + l2*cos(q_i_1(2))*sin(q_i_1(1)) - l5*sin(q_i_1(6))*(cos(q_i_1(1))*cos(q_i_1(4)) + sin(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))) - l5*cos(q_i_1(6))*(sin(q_i_1(5))*(cos(q_i_1(1))*sin(q_i_1(4)) - cos(q_i_1(4))*(cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) + cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2)))) - cos(q_i_1(5))*(sin(q_i_1(1))*sin(q_i_1(2))*sin(q_i_1(3)) - cos(q_i_1(2))*cos(q_i_1(3))*sin(q_i_1(1)))) - l3*cos(q_i_1(2))*sin(q_i_1(1))*sin(q_i_1(3)) - l3*cos(q_i_1(3))*sin(q_i_1(1))*sin(q_i_1(2))]
                         [                                                                                                                                                               cos(q_i_1(2) + q_i_1(3))*sin(q_i_1(4))*sin(q_i_1(6)) - cos(q_i_1(6))*(sin(q_i_1(2) + q_i_1(3))*cos(q_i_1(5)) + cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(4))*sin(q_i_1(5))),                                                                                                                                                              sin(q_i_1(6))*(sin(q_i_1(2) + q_i_1(3))*cos(q_i_1(5)) + cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(4))*sin(q_i_1(5))) + cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(6))*sin(q_i_1(4)),                                                                                                     cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(4))*cos(q_i_1(5)) - sin(q_i_1(2) + q_i_1(3))*sin(q_i_1(5)),                                                                                                                                                  l0 + l1 + l3*cos(q_i_1(2) + q_i_1(3)) - l4*sin(q_i_1(2) + q_i_1(3)) + l2*sin(q_i_1(2)) - (l5*cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(4) + q_i_1(6)))/2 + (l5*cos(q_i_1(4) - q_i_1(6))*cos(q_i_1(2) + q_i_1(3)))/2 - l5*sin(q_i_1(2) + q_i_1(3))*cos(q_i_1(5))*cos(q_i_1(6)) + (l5*sin(q_i_1(4) - q_i_1(5))*cos(q_i_1(2) + q_i_1(3))*cos(q_i_1(6)))/2 - (l5*cos(q_i_1(2) + q_i_1(3))*sin(q_i_1(4) + q_i_1(5))*cos(q_i_1(6)))/2]
                         [                                                                                                                                                                                                                                                          0,                                                                                                                                                                                                                                                         0,                                                                                                                                                       0,                                                                                                                                                                                                                                                                                                                                                                                                       1]];
            
                pe = H0_ee(1:3,end);
            
                q_i = transpose(Jve0)*(pd_k-pe)+q_i_1;
            
                q_i_1 = q_i;
                if norm((pd_k-pe), inf) < 0.000001
                    break;
                end
            end
            qd = q_i;
        end
        controller = 2;
    end

    if controller == 1
        qd_k = q_k;
        qddot_k = qdot_k;
        qddotdot_k = qdotdot_k;
        [v_control, thetad_k] =...
        controller_adaptive_cartesian_position_control(...
            q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
            pd_k, pddot_k, pddotdot_k, t_k);
    elseif controller == 2
        qd_k = 0.9*qd_k_1 + 0.1*qd;

        if t_k>0
            if t_k ~= t_k_1
                qddot_k = (qd_k - qd_k_1)./delta_t;
                qddotdot_k = (qddot_k - qddot_k_1)./delta_t;
            else
                qddot_k = qddot_k_1;
                qddotdot_k = qddotdot_k_1;
            end
        else
            qddot_k = zeros(3,1);
            qddotdot_k = zeros(3,1);
        end
        [v_control, thetad_k] =...
        controller_adaptive_robust_2_loop_control(...
            q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
            qd_k, zeros(number_of_joint,1), qddotdot_k, t_k);
    end

    was_inside_the_ball_return = was_inside_the_ball;
    controller_return = controller;
    collision_point_return = collision_point;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Prepare for the next loop
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    t_k_1 = t_k;
    pe_k_1 = pe_k;
    pedot_k_1 = pedot_k;
    pedotdot_k_1 = pedotdot_k;
    pd_k_1 = pd_k;
    pddot_k_1 = pddot_k;
    pddotdot_k_1 = pddotdot_k;
    qd_k_1 = qd_k;
    qddot_k_1 = qddot_k;
    qddotdot_k_1 = qddotdot_k;
    is_collision_detected_k_1 = is_collision_detected;
end