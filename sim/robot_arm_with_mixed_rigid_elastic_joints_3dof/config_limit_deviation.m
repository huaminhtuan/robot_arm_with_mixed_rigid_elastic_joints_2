config_soft_joints;

k = 1;
for i=1:number_of_joint
    if is_soft_joint(i) == 1 % elastic joints
        if (theta(k)-q(i)) > 0.523599
            q(i) = theta(k) - 0.523599;
        elseif (theta(k)-q(i)) < -0.523599
            q(i) = theta(k) + 0.523599;
        end
        k = k+1;
    else % rigid joints
    end
end