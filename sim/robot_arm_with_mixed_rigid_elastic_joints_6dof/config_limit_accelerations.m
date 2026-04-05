%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Limit motor angular accelerations
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
for i=1:number_of_elastic_joint
    if thetadotdot(i) > 25
        thetadotdot(i) = 25;
    elseif thetadotdot(i) < -25
        thetadotdot(i) = -25;
    end
end

for i=1:number_of_elastic_joint
    if (thetadot(i)>=6.283185 && thetadotdot(i)>0) ||...
        (thetadot(i)<=-6.283185 && thetadotdot(i)<0)
        thetadotdot(i) = 0;
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Limit joint angular accelerations
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
for i=1:number_of_joint
    if qdotdot(i) > 10
        qdotdot(i) = 10;
    elseif qdotdot(i) < -10
        qdotdot(i) = -10;
    end
end

for i=1:number_of_joint
    if (qdot(i)>=3.141593 && qdotdot(i)>0) ||...
        (qdot(i)<=-3.141593 && qdotdot(i)<0)
        qdotdot(i) = 0;
    end
end