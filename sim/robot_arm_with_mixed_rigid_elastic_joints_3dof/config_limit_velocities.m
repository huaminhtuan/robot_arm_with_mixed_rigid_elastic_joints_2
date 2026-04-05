%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Limit motor angular velocities
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
for i=1:number_of_elastic_joint
    if thetadot(i) > 6.283185
        thetadot(i) = 6.283185;
    elseif thetadot(i) < -6.283185
        thetadot(i) = -6.283185;
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Limit joint angular velocities
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
for i=1:number_of_joint
    if qdot(i) > 3.141593
        qdot(i) = 3.141593;
    elseif qdot(i) < -3.141593
        qdot(i) = -3.141593;
    end
end