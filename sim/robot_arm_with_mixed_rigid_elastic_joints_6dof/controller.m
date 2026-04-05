%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [consig, con_output] = controller(con_type, q_k, qdot_k, qdotdot_k,...
                            theta_k, thetadot_k, thetadotdot_k,...
                            we, rd_k, rddot_k, rddotdot_k, t_k)
    % Notice: thetad must be always placed at the first column of the con_output
    con_output = {};
    switch con_type
        case ControllerType.AdaptiveInverseDynamicsPositionController
            [consig, thetad] = controller_adaptive_inverse_dyn_pos_control(...
                q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                rd_k, rddot_k, rddotdot_k, t_k);

            con_output = cell(1,1);
            con_output{1} = thetad;
        case ControllerType.AdaptiveRobust2LoopControl
            [consig, thetad, uq_ct, uq_ro, uq_tr, utheta_ct, utheta_ro, utheta_tr, PHI] = controller_adaptive_robust_2_loop_control(...
                q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                rd_k, rddot_k, rddotdot_k, t_k);
            con_output = cell(8,1);
            con_output{1} = thetad;
            con_output{2} = uq_ct;
            con_output{3} = uq_ro;
            con_output{4} = uq_tr;
            con_output{5} = utheta_ct;
            con_output{6} = utheta_ro;
            con_output{7} = utheta_tr;
            con_output{8} = PHI;
        case ControllerType.AdaptiveCartesianPositionControl
            [consig, thetad, q_d_dot, q_d_dotdot] = controller_adaptive_cartesian_position_control(...
                q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                rd_k, rddot_k, rddotdot_k, t_k);
            con_output = cell(3,1);
            con_output{1} = thetad;
            con_output{2} = q_d_dot;
            con_output{3} = q_d_dotdot;
        case ControllerType.CartesianSpaceControlAndJointSpaceControl
            [consig, thetad, qd_k, was_inside_the_ball, controller_return, is_collision_detected, collision_point, pd_k] = controller_cartesian_space_control_and_joint_space_control(...
                q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                we, rd_k, rddot_k, rddotdot_k, t_k);
            con_output = cell(6,1);
            con_output{1} = thetad;
            con_output{2} = qd_k;
            con_output{3} = was_inside_the_ball;
            con_output{4} = is_collision_detected;
            con_output{5} = collision_point;
            con_output{6} = pd_k;
        case ControllerType.ImpCtrlSecondOrderSlidingModeControl
            [consig, thetad, sigma_1, sigmadot_1, sigma_2, sigmadot_2, wd] = controller_imp_sosmc(...
                q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                we, rd_k, rddot_k, rddotdot_k, t_k);
            con_output = cell(6,1);
            con_output{1} = thetad;
            con_output{2} = sigma_1;
            con_output{3} = sigmadot_1;
            con_output{4} = sigma_2;
            con_output{5} = sigmadot_2;
            con_output{6} = wd;
        case ControllerType.ImpCtrlSlidingModeControl
            [consig, thetad, sigma_1, sigma_2, wd] = controller_imp_smc(...
                q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                we, rd_k, rddot_k, rddotdot_k, t_k);
            con_output = cell(4,1);
            con_output{1} = thetad;
            con_output{2} = sigma_1;
            con_output{3} = sigma_2;
            con_output{4} = wd;
        case ControllerType.ImpCtrlRo
            [consig, thetad, wd, epdot, epdotdot, u1] = controller_imp_ro(...
                q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                rd_k, rddot_k, rddotdot_k, t_k);
            con_output = cell(5,1);
            con_output{1} = thetad;
            con_output{2} = wd;
            con_output{3} = epdot;
            con_output{4} = epdotdot;
            con_output{5} = u1;
        case ControllerType.IntCtrlRo
            [consig, thetad, wd, u1, ep_dot, ep_dotdot, eo, eo_dot, eo_dotdot, delta_q, qd] = controller_intctrl_ro(...
                q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                rd_k, rddot_k, rddotdot_k, t_k);
            con_output = cell(10,1);
            con_output{1} = thetad;
            con_output{2} = wd;
            con_output{3} = u1;
            con_output{4} = ep_dot;
            con_output{5} = ep_dotdot;
            con_output{6} = eo;
            con_output{7} = eo_dot;
            con_output{8} = eo_dotdot;
            con_output{9} = delta_q;
            con_output{10} = qd;
        otherwise
    end
end