function xh = ekf_step(uL, uR, e, th_cam, ok, t)
% Called every 0.02 s. uL, uR = TRUE wheel speeds [m/s] (only used to
% create noisy sensor readings). e, th_cam, ok = camera outputs.
% Output xh = estimated pose [x; y; theta]
persistent x P
p = params(); dt = 0.02;
if isempty(x) || t < dt/2                      % reset at the start of each run
    x = [0; -p.lane_w/2; 0];
    P = diag([1e-4, 4e-4, 8e-3]);
end

%% PART A: simulated sensors
enc_L = 1.02*uL + 0.01*randn;                  % encoders: 2% error + noise
enc_R = 1.02*uR + 0.01*randn;
gyro  = (uR - uL)/p.track + 0.005 + 0.02*randn; % IMU gyro: bias + noise

%% PART B: EKF prediction (encoders give speed, gyro gives turn rate)
if t >= dt/2
    v = (enc_L + enc_R)/2;
    a = x(3) + 0.5*dt*gyro;
    F = [1 0 -v*sin(a)*dt; 0 1 v*cos(a)*dt; 0 0 1];
    x = x + dt*[v*cos(a); v*sin(a); gyro];
    Q = diag([1e-6, 1e-6, 5e-7]);
    P = F*P*F' + Q;
end

%% PART C: EKF correction (camera, 10 times per second)
if ok > 0.5 && mod(round(t/dt), 5) == 0
    z = [-p.lane_w/2 + e; th_cam];             % measured y and heading
    H = [0 1 0; 0 0 1];
    R = diag([0.005^2, deg2rad(1)^2]);
    K = P*H'/(H*P*H' + R);
    x = x + K*(z - H*x);
    P = (eye(3) - K*H)*P;
end
xh = x;
end
