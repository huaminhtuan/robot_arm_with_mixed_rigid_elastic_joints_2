%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [consig, con_output] = controller(con_type, q_k, qdot_k, qdotdot_k,...
                            theta_k, thetadot_k, thetadotdot_k,...
                            we, rd_k, rddot_k, rddotdot_k, t_k)
    % Notice: thetad must be always placed at the last column of the con_output
    con_output = {};
    switch con_type
        case ControllerType.InverseDynamicsPositionController
            [consig, thetad] = controller_inverse_dyn_pos_control(q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                                              rd_k, rddot_k, rddotdot_k, t_k);

            con_output = cell(1,1);
            con_output{1} = thetad;
        case ControllerType.AdaptiveInverseDynamicsPositionController
            [consig, thetad] = controller_adaptive_inverse_dyn_pos_control(q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                                              rd_k, rddot_k, rddotdot_k, t_k);

            con_output = cell(1,1);
            con_output{1} = thetad;
        otherwise
    end
end