clc; clear; close all;

%TASK 1: MODELING THE DC MOTOR
fprintf('TASK 1: DC MOTOR MODELING\n');

%DC Motor Parameters
J = 0.02;
b = 0.05;
K = 0.02;
R = 2;
L = 1;

fprintf('DC Motor Physical Parameters:\n');
fprintf('  J (Moment of Inertia)    : %.3f kg·m^2\n', J);
fprintf('  b (Damping Coefficient)  : %.3f N·m·s\n', b);
fprintf('  K (Torque/EMF Constant)  : %.3f Nm/A or V·s/rad\n', K);
fprintf('  R (Armature Resistance)  : %.1f Ohm\n', R);
fprintf('  L (Armature Inductance)  : %.1f H\n\n', L);

%Transfer Function
num = K;
den = conv([J b], [L R]);
den(end) = den(end) + K^2;
sys = tf(num, den);

fprintf('Transfer Function θ(s)/V(s):\n');
disp(sys);

%State-Space Representation
A = [0      1           0;
     0     -b/J        K/J;
     0     -K/L       -R/L];
B = [0; 0; 1/L];
C = [1 0 0];
D = 0;

sys_ss = ss(A, B, C, D);

%System Stability Analysis
poles = pole(sys);
fprintf('System Poles: ');
fprintf('%.4f ', poles);
fprintf('\n');
if all(real(poles) < 0)
    fprintf('System is STABLE (all poles have negative real parts)\n\n');
else
    fprintf('System is UNSTABLE or MARGINAL\n\n');
end

%TASK 2: DESIGN PID CONTROLLER (auto-tune)
fprintf('TASK 2: PID CONTROLLER DESIGN\n');

%Auto-tune PID Controller
[PID_auto, info] = pidtune(sys, 'PID');

Kp_auto = PID_auto.Kp;
Ki_auto = PID_auto.Ki;
Kd_auto = PID_auto.Kd;

fprintf('Auto-tuned PID Controller Gains:\n');
fprintf('  Kp (Proportional Gain) : %.6f\n', Kp_auto);
fprintf('  Ki (Integral Gain)     : %.6f\n', Ki_auto);
fprintf('  Kd (Derivative Gain)   : %.6f\n\n', Kd_auto);

%TASK 3: SIMULATION OF STEP RESPONSE
fprintf('TASK 3: STEP RESPONSE SIMULATION\n');

%Closed-loop System
C_pid = pid(Kp_auto, Ki_auto, Kd_auto);
CL_PID = feedback(C_pid * sys, 1);

%Simulation Parameters
t = 0:0.01:5;
setPoint = pi/2;

%Step Response
[yPID, tPID] = step(CL_PID * setPoint, t);

%Performance Metrics
infoPID = stepinfo(yPID, tPID, setPoint);

fprintf('Step Response Performance Metrics:\n');
fprintf('  Rise Time       : %s seconds\n', num2str(infoPID.RiseTime));
fprintf('  Settling Time   : %s seconds\n', num2str(infoPID.SettlingTime));
fprintf('  Overshoot       : %s %%\n', num2str(infoPID.Overshoot));
fprintf('  Final Value     : %.2f degrees\n', yPID(end)*(180/pi));
fprintf('  Steady-State Err: %.4f degrees\n\n', (setPoint - yPID(end))*(180/pi));

%Plot Step Response
figure('Color', [1 1 1], 'Position', [100 100 900 550]);
plot(tPID, yPID*(180/pi), 'b', 'LineWidth', 2.5); hold on;
yline(90, 'k--', 'LineWidth', 1.5, 'Label', 'Setpoint (90°)', 'FontSize', 10);

xlabel('Time (seconds)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Position (degrees)', 'FontSize', 12, 'FontWeight', 'bold');
title('PID Controller Step Response: 0° → 90°', 'FontSize', 14, 'FontWeight', 'bold');
legend('PID Response', 'Setpoint', 'Location', 'southeast', 'FontSize', 10);
grid on;
xlim([0 5]);
ylim([0 110]);

%TASK 4: DISTURBANCE TEST
fprintf('TASK 4: DISTURBANCE REJECTION TEST\n');

%Disturbance Parameters
dist_time = 2;
dist_duration = 0.3;
dist_magnitude = -1.0;

%Disturbance Signal
dist_signal = dist_magnitude * ((t >= dist_time) & (t < (dist_time + dist_duration)));
input_signal = (setPoint) * ones(size(t)) + dist_signal;

%Disturbed Response
[yPID_disturbed, t_sim] = lsim(CL_PID, input_signal, t);

%Recovery Analysis
recovery_threshold = 0.02 * setPoint;
postDistIdx = find(t >= (dist_time + dist_duration));
recovery_time = NaN;
if ~isempty(postDistIdx)
    diff_abs = abs(yPID_disturbed(postDistIdx) - setPoint);
    idx_good = find(diff_abs < recovery_threshold, 1, 'first');
    if ~isempty(idx_good)
        recovery_time = t(postDistIdx(idx_good)) - dist_time;
    end
end

%Maximum Deviation
rangeIdx = (t >= dist_time) & (t <= (dist_time + 1));
if any(rangeIdx)
    [min_val, ~] = min(yPID_disturbed(rangeIdx));
    max_deviation_deg = (setPoint - min_val) * (180/pi);
else
    max_deviation_deg = NaN;
end

fprintf('Disturbance Response:\n');
fprintf('  Maximum Deviation       : %.2f degrees\n', max_deviation_deg);
if ~isnan(recovery_time)
    fprintf('  Recovery Time           : %.3f seconds\n\n', recovery_time);
else
    fprintf('  Recovery Time           : Not returned to 2%% band within simulated time\n\n');
end

%Plot Disturbance Response
figure('Color', [1 1 1], 'Position', [100 100 900 550]);
plot(t, yPID*(180/pi), 'b', 'LineWidth', 2.0); hold on;
plot(t, yPID_disturbed*(180/pi), 'r', 'LineWidth', 2.0);
yline(90, 'k--', 'LineWidth', 1.5);
xline(dist_time, 'k:', 'LineWidth', 1.5, 'Label', 'Disturbance start', 'FontSize', 10);

patch([dist_time dist_time+dist_duration dist_time+dist_duration dist_time], ...
      [0 0 110 110], 'yellow', 'FaceAlpha', 0.15, 'EdgeColor', 'none');

xlabel('Time (seconds)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Position (degrees)', 'FontSize', 12, 'FontWeight', 'bold');
title('PID Response: Without vs With Disturbance', 'FontSize', 14, 'FontWeight', 'bold');
legend('Without Disturbance', 'With Disturbance', 'Setpoint', 'Location', 'best', 'FontSize', 10);
grid on;
xlim([0 5]);
ylim([0 110]);

%TASK 5: CONTROLLER COMPARISON (P, PI, PID)
fprintf('TASK 5: CONTROLLER COMPARISON\n');

%Controller Definitions
C_P  = pid(Kp_auto, 0, 0);
C_PI = pid(Kp_auto, Ki_auto, 0);
C_PID = pid(Kp_auto, Ki_auto, Kd_auto);

CL_P  = feedback(C_P * sys, 1);
CL_PI = feedback(C_PI * sys, 1);
CL_PID_comp = feedback(C_PID * sys, 1);

%Setpoint Compensation for P Controller
G_dc = dcgain(sys);
SS_gain_P = (Kp_auto * G_dc) / (1 + Kp_auto * G_dc);
setPoint_compensated = setPoint / SS_gain_P;

%Step Responses
[yP, ~]   = step(CL_P * setPoint_compensated, t);
[yPI, ~]  = step(CL_PI * setPoint, t);
[yPIDc, ~] = step(CL_PID_comp * setPoint, t);

%Performance Metrics
infoP = stepinfo(yP, t, setPoint);
infoPI = stepinfo(yPI, t, setPoint);
infoPIDc = stepinfo(yPIDc, t, setPoint);

%Performance Comparison Table
fprintf('Performance Comparison Table:\n');
fprintf('--------------------------------------------------------------------------\n');
fprintf('Controller | Rise Time (s) | Settling Time (s) | Overshoot (%%) | Final Value (deg)\n');
fprintf('--------------------------------------------------------------------------\n');
fprintf('P    :   %10s   |   %12s   |   %8s   |   %8.2f\n', ...
    num2str(infoP.RiseTime), num2str(infoP.SettlingTime), num2str(infoP.Overshoot), yP(end)*(180/pi));
fprintf('PI   :   %10s   |   %12s   |   %8s   |   %8.2f\n', ...
    num2str(infoPI.RiseTime), num2str(infoPI.SettlingTime), num2str(infoPI.Overshoot), yPI(end)*(180/pi));
fprintf('PID  :   %10s   |   %12s   |   %8s   |   %8.2f\n', ...
    num2str(infoPIDc.RiseTime), num2str(infoPIDc.SettlingTime), num2str(infoPIDc.Overshoot), yPIDc(end)*(180/pi));
fprintf('--------------------------------------------------------------------------\n\n');

%Plot Controller Comparison
figure('Color', [1 1 1], 'Position', [100 100 900 550]);
plot(t, yP*(180/pi), 'r--', 'LineWidth', 2.0); hold on;
plot(t, yPI*(180/pi), 'b-.', 'LineWidth', 2.0);
plot(t, yPIDc*(180/pi), 'g-', 'LineWidth', 2.0);
yline(90, 'k--', 'LineWidth', 1.5);

xlabel('Time (seconds)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Position (degrees)', 'FontSize', 12, 'FontWeight', 'bold');
title('Controller Comparison: P vs PI vs PID', 'FontSize', 14, 'FontWeight', 'bold');
legend('P Controller (Compensated)', 'PI Controller', 'PID Controller', 'Setpoint', ...
    'Location', 'southeast', 'FontSize', 11);
grid on;
xlim([0 5]);
ylim([0 110]);

fprintf('ANALYSIS SUMMARY:\n');
fprintf(' - P: Fast but requires compensation for steady-state error\n');
fprintf(' - PI: Eliminates steady-state error but may have overshoot\n');
fprintf(' - PID: Optimal balance of speed, accuracy and disturbance rejection\n\n');
