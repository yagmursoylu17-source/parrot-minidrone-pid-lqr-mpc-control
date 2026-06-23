%% 02_LQR_project230.m
% Project-230 Parrot Minidrone modeli için LQR kontrolcü tasarımı
% Bu script, linearAirframe modeli üzerinden LQR gain hesabı ve sonuç grafiklerini üretir.

clc;
close all;

%% 1. Project path ayarı
addpath(genpath(pwd));
rehash toolboxcache;

%% 2. Proje ve ana modeli aç
if exist('parrotMinidroneHover.prj','file')
    openProject('parrotMinidroneHover.prj');
end

open_system('mainModels/parrotMinidroneHover.slx');

%% 3. Linear Airframe seçimi
% 0: Linear Airframe, 1: Nonlinear Airframe
VSS_VEHICLE = 0;
VSS_VISUALIZATION = 0;
VSS_SENSORS = 0;
VSS_ENVIRONMENT = 0;

assignin('base','VSS_VEHICLE',VSS_VEHICLE);
assignin('base','VSS_VISUALIZATION',VSS_VISUALIZATION);
assignin('base','VSS_SENSORS',VSS_SENSORS);
assignin('base','VSS_ENVIRONMENT',VSS_ENVIRONMENT);

%% 4. Linear modelin açılması
open_system('linearAirframe');

%% 5. State-space matrislerinin alınması
% Linear Model bloğunda:
% A = linsys.a
% B = linsys.b
% C = linsys.c
% D = linsys.d
% olarak tanımlıdır.

A = linsys.a;
B_all = linsys.b;
C = linsys.c;
D = linsys.d;

disp('State-space model dimensions:')
disp(['A size = ', mat2str(size(A))])
disp(['B size = ', mat2str(size(B_all))])
disp(['C size = ', mat2str(size(C))])
disp(['D size = ', mat2str(size(D))])

%% 6. Kontrol edilebilirlik analizi
Co = ctrb(A,B_all);
rank_Co = rank(Co);

disp('Controllability rank:')
disp(rank_Co)

%% 7. LQR gain hesabı
Q = eye(size(A,1));
R = eye(size(B_all,2));

K_lqr_all = lqr(A,B_all,Q,R);

% Simülasyonda yüksek kazançlar divergence oluşturduğu için düşük ölçekleme uygulanmıştır.
K_lqr = 1e-6*K_lqr_all;

disp('LQR gain matrix size:')
disp(size(K_lqr))

%% 8. Başlangıç bozucusu
% Euler açıları için küçük başlangıç bozucusu verilir.
x0 = zeros(size(A,1),1);

if length(x0) >= 9
    x0(7) = 0.2;
    x0(8) = 0.2;
    x0(9) = 0.1;
end

%% 9. Workspace'e atama
assignin('base','A',A);
assignin('base','B_all',B_all);
assignin('base','C',C);
assignin('base','D',D);
assignin('base','Q',Q);
assignin('base','R',R);
assignin('base','K_lqr_all',K_lqr_all);
assignin('base','K_lqr',K_lqr);
assignin('base','x0',x0);

%% 10. Simülasyon
% Simulink modelinde LQR_Flight_Controller bloğunda:
% Gain = -K_lqr
% Multiplication = Matrix(K*u)
% To Workspace variable name = lqr_states
% Save format = Array
% olmalıdır.

set_param('parrotMinidroneHover','StopTime','2');

disp('Running LQR simulation...')
sim('parrotMinidroneHover');

%% 11. Sonuçların çizdirilmesi
lqr_plot = squeeze(lqr_states)';

figure;
plot(lqr_plot(:,1:3),'LineWidth',1.2)
grid on
legend('Euler1','Euler2','Euler3','Location','best')
title('LQR Euler Response')
xlabel('Time step')
ylabel('Angle')

exportgraphics(gcf,'GNC_Teslim_Dosyalari/LQR_results/LQR_Euler_Response.png','Resolution',300)

figure;
plot(lqr_plot(:,4:6),'LineWidth',1.2)
grid on
legend('Omega1','Omega2','Omega3','Location','best')
title('LQR Angular Rate Response')
xlabel('Time step')
ylabel('Angular rate')

exportgraphics(gcf,'GNC_Teslim_Dosyalari/LQR_results/LQR_Angular_Rate_Response.png','Resolution',300)

figure;
plot(lqr_plot,'LineWidth',1.0)
grid on
legend('Euler1','Euler2','Euler3','Omega1','Omega2','Omega3','V1','V2','V3','X1','X2','X3','Location','best')
title('LQR Linear Airframe State Response')
xlabel('Time step')
ylabel('State value')

exportgraphics(gcf,'GNC_Teslim_Dosyalari/LQR_results/LQR_State_Response.png','Resolution',300)

disp('LQR script completed successfully.')%% 02_LQR_project230.m
% Project-230 Parrot Minidrone modeli için LQR kontrolcü tasarımı
% Bu script, linearAirframe modeli üzerinden LQR gain hesabı ve sonuç grafiklerini üretir.

clc;
close all;

%% 1. Project path ayarı
addpath(genpath(pwd));
rehash toolboxcache;

%% 2. Proje ve ana modeli aç
if exist('parrotMinidroneHover.prj','file')
    openProject('parrotMinidroneHover.prj');
end

open_system('mainModels/parrotMinidroneHover.slx');

%% 3. Linear Airframe seçimi
% 0: Linear Airframe, 1: Nonlinear Airframe
VSS_VEHICLE = 0;
VSS_VISUALIZATION = 0;
VSS_SENSORS = 0;
VSS_ENVIRONMENT = 0;

assignin('base','VSS_VEHICLE',VSS_VEHICLE);
assignin('base','VSS_VISUALIZATION',VSS_VISUALIZATION);
assignin('base','VSS_SENSORS',VSS_SENSORS);
assignin('base','VSS_ENVIRONMENT',VSS_ENVIRONMENT);

%% 4. Linear modelin açılması
open_system('linearAirframe');

%% 5. State-space matrislerinin alınması
% Linear Model bloğunda:
% A = linsys.a
% B = linsys.b
% C = linsys.c
% D = linsys.d
% olarak tanımlıdır.

A = linsys.a;
B_all = linsys.b;
C = linsys.c;
D = linsys.d;

disp('State-space model dimensions:')
disp(['A size = ', mat2str(size(A))])
disp(['B size = ', mat2str(size(B_all))])
disp(['C size = ', mat2str(size(C))])
disp(['D size = ', mat2str(size(D))])

%% 6. Kontrol edilebilirlik analizi
Co = ctrb(A,B_all);
rank_Co = rank(Co);

disp('Controllability rank:')
disp(rank_Co)

%% 7. LQR gain hesabı
Q = eye(size(A,1));
R = eye(size(B_all,2));

K_lqr_all = lqr(A,B_all,Q,R);

% Simülasyonda yüksek kazançlar divergence oluşturduğu için düşük ölçekleme uygulanmıştır.
K_lqr = 1e-6*K_lqr_all;

disp('LQR gain matrix size:')
disp(size(K_lqr))

%% 8. Başlangıç bozucusu
% Euler açıları için küçük başlangıç bozucusu verilir.
x0 = zeros(size(A,1),1);

if length(x0) >= 9
    x0(7) = 0.2;
    x0(8) = 0.2;
    x0(9) = 0.1;
end

%% 9. Workspace'e atama
assignin('base','A',A);
assignin('base','B_all',B_all);
assignin('base','C',C);
assignin('base','D',D);
assignin('base','Q',Q);
assignin('base','R',R);
assignin('base','K_lqr_all',K_lqr_all);
assignin('base','K_lqr',K_lqr);
assignin('base','x0',x0);

%% 10. Simülasyon
% Simulink modelinde LQR_Flight_Controller bloğunda:
% Gain = -K_lqr
% Multiplication = Matrix(K*u)
% To Workspace variable name = lqr_states
% Save format = Array
% olmalıdır.

set_param('parrotMinidroneHover','StopTime','2');

disp('Running LQR simulation...')
sim('parrotMinidroneHover');

%% 11. Sonuçların çizdirilmesi
lqr_plot = squeeze(lqr_states)';

figure;
plot(lqr_plot(:,1:3),'LineWidth',1.2)
grid on
legend('Euler1','Euler2','Euler3','Location','best')
title('LQR Euler Response')
xlabel('Time step')
ylabel('Angle')

exportgraphics(gcf,'GNC_Teslim_Dosyalari/LQR_results/LQR_Euler_Response.png','Resolution',300)

figure;
plot(lqr_plot(:,4:6),'LineWidth',1.2)
grid on
legend('Omega1','Omega2','Omega3','Location','best')
title('LQR Angular Rate Response')
xlabel('Time step')
ylabel('Angular rate')

exportgraphics(gcf,'GNC_Teslim_Dosyalari/LQR_results/LQR_Angular_Rate_Response.png','Resolution',300)

figure;
plot(lqr_plot,'LineWidth',1.0)
grid on
legend('Euler1','Euler2','Euler3','Omega1','Omega2','Omega3','V1','V2','V3','X1','X2','X3','Location','best')
title('LQR Linear Airframe State Response')
xlabel('Time step')
ylabel('State value')

exportgraphics(gcf,'GNC_Teslim_Dosyalari/LQR_results/LQR_State_Response.png','Resolution',300)

disp('LQR script completed successfully.')