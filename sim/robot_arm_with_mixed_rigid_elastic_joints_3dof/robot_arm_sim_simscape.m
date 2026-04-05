if ~bdIsLoaded('robot')
    open_system('robot.slx');
end

% consig = [0 0 0
%           consig_plot];
% torq_sim = timeseries(consig,T);
qsim = timeseries(qT(:,1:number_of_joint),T);

sim('robot','StartTime','0','StopTime',string(Tfinal),'FixedStep','0.0001');