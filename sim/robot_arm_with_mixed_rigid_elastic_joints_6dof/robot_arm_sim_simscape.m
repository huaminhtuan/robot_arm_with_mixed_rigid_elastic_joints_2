if ~bdIsLoaded('robot')
    open_system('robot.slx');
end

qsim = timeseries(qT(:,1:number_of_joint),T);

if obstable_enable == true
	set_param('robot/Obstacle 1','commented','off');
else
	set_param('robot/Obstacle 1','commented','on');
end

switch con_type
    case ControllerType.AdaptiveInverseDynamicsPositionController
    case ControllerType.AdaptiveRobust2LoopControl
    case ControllerType.ImpCtrlSecondOrderSlidingModeControl
    case ControllerType.ImpCtrlRo
    case ControllerType.IntCtrlRo
    otherwise
end

sim('robot','StartTime','0','StopTime',string(Tfinal),'FixedStep','0.0001');