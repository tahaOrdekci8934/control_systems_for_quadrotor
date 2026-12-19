% Setup
clear; clc; close all;
s = tf('s');

% Analysis: P vs PD on a roll axis (gains -> behavior)
J  = 0.01;   % roll inertia [kg*m^2]
Kp = 1;      % proportional gain
Kd = 0.1;    % derivative gain

G     = 1/(J*s^2);                 % double integrator plant
C     = Kp;                        % P controller
Cpd   = Kp + Kd*s;                 % PD controller (derivative on error)
Tp    = feedback(G*C, 1);
Tpd   = feedback(G*Cpd, 1);
Tgyro = Kp/(J*s^2 + Kd*s + Kp);    % PD with derivative on measurement (gyro)

wn = sqrt(Kp/J);
period = 2*pi/wn;

figure;
step(Tp, Tpd, Tgyro, 2);
yline(1, '--r', 'Reference');
xlabel('Time'); ylabel('Output');
title('Comparison: P vs PD');
legend('P', 'PD (error)', 'PD (gyro)', 'Reference');

disp('- Analysis -');
disp(['wn = ', num2str(wn), ' rad/s, Period = ', num2str(period), ' s']);
disp('Poles P:');        disp(pole(Tp));
disp('Poles PD error:'); disp(pole(Tpd));
disp('Poles PD gyro:');  disp(pole(Tgyro));

info2 = stepinfo(Tpd);
info3 = stepinfo(Tgyro);
disp(['PD from error: overshoot %', num2str(info2.Overshoot), ', Ts = ', num2str(info2.SettlingTime), ' s']);
disp(['PD from gyro:  overshoot %', num2str(info3.Overshoot), ', Ts = ', num2str(info3.SettlingTime), ' s']);

% Design: gains from specs (specs -> gains)
J2      = 0.02;   % new inertia [kg*m^2]
Zeta    = 0.8;    % target damping ratio
Ts_goal = 1;      % target settling time [s] (2% criterion)

sigma = 4/Ts_goal;      % required decay rate
wn2   = sigma/Zeta;     % natural frequency
Kp2   = J2*wn2^2;       % proportional gain
Kd2   = 2*Zeta*wn2*J2;  % derivative gain

T4 = Kp2/(J2*s^2 + Kd2*s + Kp2);

figure;
step(T4, 2);
yline(1, '--r', 'Reference');
xlabel('Time'); ylabel('Output');
title('PD design: Ts = 1 s, zeta = 0.8');
legend('PD (gyro) design', 'Reference');

fprintf('\n');

disp('- Design -');
disp(['wn2 = ', num2str(wn2), ' rad/s']);
disp(['Kp2 = ', num2str(Kp2), ', Kd2 = ', num2str(Kd2)]);
disp('Poles T4:'); disp(pole(T4));

info4 = stepinfo(T4);
disp(['Design: overshoot %', num2str(info4.Overshoot), ', Ts = ', num2str(info4.SettlingTime), ' s']);