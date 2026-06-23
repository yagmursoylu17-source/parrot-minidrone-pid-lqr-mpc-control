%% MPC_project230.m
% Project-230 linearAirframe model for MPC design

clc;
close all;
scriptDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(scriptDir);

cd(projectRoot);
addpath(genpath(projectRoot));
rehash toolboxcache;

if exist(fullfile(projectRoot,'parrotMinidroneHover.prj'),'file')
    openProject(fullfile(projectRoot,'parrotMinidroneHover.prj'));
else
    disp('Project file was not found. Continuing without opening project file.');
end
try
    run('utilities/startVars.m');
catch ME
    disp('startVars could not be run. Continuing.');
    disp(ME.message)
end

if exist(fullfile(projectRoot,'mainModels','parrotMinidroneHover.slx'),'file')
    open_system(fullfile(projectRoot,'mainModels','parrotMinidroneHover.slx'));
else
    disp('Main model file was not found.');
end

if exist(fullfile(projectRoot,'nonlinearAirframe','nonlinearAirframe.slx'),'file')
    open_system(fullfile(projectRoot,'nonlinearAirframe','nonlinearAirframe.slx'));
elseif exist(fullfile(projectRoot,'nonlinearAirframe'),'dir')
    open_system('nonlinearAirframe');
else
    disp('Nonlinear airframe model was not found.');
end
if ~exist('linsys','var')
    if exist('linearAirframe/linearizedAirframe.mat','file')
        load('linearAirframe/linearizedAirframe.mat');
    elseif exist('work/linearizedAirframe.mat','file')
        load('work/linearizedAirframe.mat');
    else
        error('linsys variable was not found and linearizedAirframe.mat could not be loaded.');
    end
end

VSS_VEHICLE = 0;
VSS_VISUALIZATION = 0;
VSS_SENSORS = 0;
VSS_ENVIRONMENT = 0;

A = linsys.a;
B = linsys.b;
C = linsys.c;
D = linsys.d;

nx = size(A,1);
nu = size(B,2);

disp('MPC model dimensions:')
disp(size(A))
disp(size(B))
disp(size(C))
disp(size(D))
%% MPC controller design

C_mpc = eye(nx);
D_mpc = zeros(nx,nu);

plant_c = ss(A,B,C_mpc,D_mpc);

Ts = 0.02;
plant_d = c2d(plant_c,Ts);

mpcobj = mpc(plant_d,Ts);

mpcobj.PredictionHorizon = 25;
mpcobj.ControlHorizon = 5;

mpcobj.Weights.OutputVariables = ones(1,nx);
mpcobj.Weights.ManipulatedVariables = 0.01*ones(1,nu);
mpcobj.Weights.ManipulatedVariablesRate = 0.1*ones(1,nu);

for i = 1:nu
    mpcobj.MV(i).Min = -10;
    mpcobj.MV(i).Max = 10;
end

x0_mpc = zeros(nx,1);
x0_mpc(7) = 0.2;
x0_mpc(8) = 0.2;
x0_mpc(9) = 0.1;

Tfinal = 2;
Nsim = round(Tfinal/Ts);

r = zeros(Nsim,nx);

simopt = mpcsimopt(mpcobj);
simopt.PlantInitialState = x0_mpc;

disp('Running MPC simulation...')
[y_mpc,t_mpc,u_mpc] = sim(mpcobj,Nsim,r,[],simopt);

if ~exist('GNC_Teslim_Dosyalari','dir')
    mkdir('GNC_Teslim_Dosyalari');
end

if ~exist('GNC_Teslim_Dosyalari/MPC_results','dir')
    mkdir('GNC_Teslim_Dosyalari/MPC_results');
end

save(fullfile(resultDir,'MPC_workspace.mat'), ...
     'mpcobj','y_mpc','t_mpc','u_mpc','x0_mpc','A','B','C','D','Ts');
figure;
plot(t_mpc,y_mpc(:,1:3),'LineWidth',1.2)
grid on
legend('State 1','State 2','State 3','Location','best')
title('MPC State Response - First Three States')
xlabel('Time (s)')
ylabel('State value')
exportgraphics(gcf,fullfile(resultDir,'MPC_State_Response_First3.png'),'Resolution',300)

figure;
plot(t_mpc,y_mpc(:,1:6),'LineWidth',1.2)
grid on
legend('State 1','State 2','State 3','State 4','State 5','State 6','Location','best')
title('MPC State Response - First Six States')
xlabel('Time (s)')
ylabel('State value')
exportgraphics(gcf,fullfile(resultDir,'MPC_State_Response_First6.png'),'Resolution',300)

figure;
plot(t_mpc,u_mpc,'LineWidth',1.1)
grid on
title('MPC Control Effort')
xlabel('Time (s)')
ylabel('Control input')
exportgraphics(gcf,fullfile(resultDir,'MPC_Control_Effort.png'),'Resolution',300)

assignin('base','mpcobj',mpcobj);
assignin('base','y_mpc',y_mpc);
assignin('base','t_mpc',t_mpc);
assignin('base','u_mpc',u_mpc);
assignin('base','x0_mpc',x0_mpc);

disp('MPC script completed successfully.')
%% Nonlinear Airframe MPC Attempt
% This part creates an actuator-only MPC object for nonlinear airframe validation attempt.

B_act = B(:,1:4);
nu_nl = size(B_act,2);

plant_nl_c = ss(A,B_act,eye(nx),zeros(nx,nu_nl));
plant_nl_d = c2d(plant_nl_c,Ts);

mpcobj_nl = mpc(plant_nl_d,Ts);

mpcobj_nl.PredictionHorizon = 25;
mpcobj_nl.ControlHorizon = 5;

mpcobj_nl.Weights.OutputVariables = ones(1,nx);
mpcobj_nl.Weights.ManipulatedVariables = 0.01*ones(1,nu_nl);
mpcobj_nl.Weights.ManipulatedVariablesRate = 0.1*ones(1,nu_nl);

for i = 1:nu_nl
    mpcobj_nl.MV(i).Min = -10;
    mpcobj_nl.MV(i).Max = 10;
end

assignin('base','mpcobj_nl',mpcobj_nl);

disp('Nonlinear airframe MPC attempt object was created as mpcobj_nl.')