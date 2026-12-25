function varargout = matlab_simulation(cmd, varargin)
% AMR simulation - all MATLAB code in one file.
%   p = matlab_simulation('params')          robot, track and tuning values
%   matlab_simulation('check', out)          plots and score after a Simulink run
%   matlab_simulation('animate', out)        animation + video after a Simulink run
%   matlab_simulation('urdf')                show the URDF robot on the track
%   matlab_simulation('urdf', out)           replay a run with the URDF robot in 3D
% Used by the Simulink blocks: 'camera', 'sonar', 'ekf', 'decision'
switch cmd
    case 'params',   varargout{1} = params();
    case 'camera',   [varargout{1:3}] = camera_lane2(varargin{:});
    case 'sonar',    varargout{1} = sonar_read(varargin{:});
    case 'ekf',      varargout{1} = ekf_step(varargin{:});
    case 'decision', varargout{1} = decision_step(varargin{:});
    case 'check',    check_run(varargin{:});
    case 'animate',  animate_run(varargin{:});
    case 'urdf',     urdf_view(varargin{:});
    otherwise,       error('matlab_simulation: unknown command "%s"', cmd);
end
end

%% ================= 1. PARAMETERS (edit values here) =================
function p = params()
% Step 1: every number of the robot and the track, in one place.
% Units: m, rad. Origin of the robot = middle of the drive-wheel axle.

% --- Robot (from robot.urdf) ---
p.r        = 0.0445;          % wheel radius
p.track    = 0.22;            % distance between wheel centres
p.wheel_w  = 0.03;            % wheel width
p.body_L   = 0.25;            % body length
p.body_W   = 0.25;            % body width
p.body_x   = 0.0995;          % body centre, ahead of the axle
p.v_max    = 0.6;             % max speed [m/s]
p.a_max    = 1.0;             % max acceleration [m/s^2]

% --- Camera (ZED Mini, left lens) ---
p.cam_x     = 0.1845;
p.cam_y     = 0.0315;
p.cam_h     = 0.0445 + 0.1573;   % height above the floor
p.cam_pitch = 0;                 % level in the URDF (positive = tilted down)
p.cam_hfov  = 1.52;
p.img_w     = 672;
p.img_h     = 376;

% --- Ultrasonic sensor (front, centre) ---
p.us_x    = 0.2334;
p.us_y    = 0;                 % centre sensor only
p.us_half = 0.1309;           % half cone angle (7.5 deg)
p.us_min  = 0.02;
p.us_max  = 4.0;

% --- IMU ---
p.imu_x = 0.0994;

% --- Track (project sheet) ---
p.lane_w    = 0.40;           % assumed: tape centre to tape centre
p.tape_w    = 0.019;          % assumed: measure your tape
p.track_len = 10;
p.obs_x     = [4 8];          % distance to each obstacle
p.obs_lane  = [1 2];          % 1 = right lane, 2 = left lane
p.obs_size  = [0.20 0.20];    % assumed: length, width

% --- Motors, controller ---
p.tau_motor = 0.15;           % motor time constant [s], assumed
p.v_ref     = 0.5;            % forward speed [m/s]
p.Kp        = 10;             % lateral error gain
p.Kh        = 4;              % heading gain

% --- Task selection and decisions (step 6) ---
p.task        = 2;            % 1 = lane following, 2 = obstacle avoidance
p.detect_dist = 1.0;          % closer than this -> change lane [m]
p.detect_n    = 3;            % readings in a row needed
p.change_len  = 0.9;          % distance used to change lane [m]
p.stop_dist   = 0.12;         % emergency stop [m]
p.x_finish    = 10.2;         % stop when the ESTIMATED distance reaches this
end

%% ================= 2. MAP =================
function map = build_map(p, task)
% x = forward along the road, y = left. The middle tape is y = 0.
map.lane_y = [-p.lane_w/2, p.lane_w/2];     % centres: right lane, left lane

if task == 1
    map.lines = [-p.lane_w, 0];             % single lane
    map.obs   = zeros(0,4);
else
    map.lines = [-p.lane_w, 0, p.lane_w];   % two lanes
    map.obs   = zeros(numel(p.obs_x), 4);   % rows: [xmin xmax ymin ymax]
    for i = 1:numel(p.obs_x)
        yc = map.lane_y(p.obs_lane(i));
        map.obs(i,:) = [p.obs_x(i), p.obs_x(i) + p.obs_size(1), ...
                        yc - p.obs_size(2)/2, yc + p.obs_size(2)/2];
    end
end
end

%% ================= 3. CAMERA AND LANE DETECTION =================
function [e, th, ok] = camera_lane2(q, xh)
% Camera + lane detection for one OR two lanes.
% q  = TRUE pose (only to draw the image)
% xh = last ESTIMATED pose (only to decide which tape is which)
% e  = measured y position + lane_w/2 (same meaning as in step 4 and 5)
p = params(); map = build_map(p, p.task);
W = 336; H = 188;

% Part A: the image (same as camera_lane.m)
f = (W/2)/tan(p.cam_hfov/2);
[u, v] = meshgrid(1:W, 1:H);
left = -(u - (W+1)/2)/f;
up   = -(v - (H+1)/2)/f;
down = sin(p.cam_pitch) - up*cos(p.cam_pitch);
floor_px = down > 0.02;
t = p.cam_h ./ max(down, 0.02);
X = p.cam_x + t.*(cos(p.cam_pitch) + up*sin(p.cam_pitch));
Y = p.cam_y + t.*left;
Xw = q(1) + cos(q(3))*X - sin(q(3))*Y;
Yw = q(2) + sin(q(3))*X + cos(q(3))*Y;
I = 0.8*ones(H, W);
for yL = map.lines
    I(floor_px & abs(Yw - yL) <= p.tape_w/2 & Xw < p.track_len + 2) = 0.1;
end
I = I + 0.05*randn(H, W);

% Part B: detection
dark = I < 0.45 & floor_px & X < 1.2;
px = zeros(1,1000); py = zeros(1,1000); n = 0;
for r = 1:H
    d = diff([0 dark(r,:) 0]);
    a = find(d == 1); b = find(d == -1) - 1;
    for k = 1:numel(a)
        if n >= 1000, break; end
        c = round((a(k) + b(k))/2);
        n = n + 1; px(n) = X(r,c); py(n) = Y(r,c);
    end
end
px = px(1:n); py = py(1:n);

ys = []; ths = []; w = [];
if n > 0
    % where each tape SHOULD appear, according to the estimate
    dist = zeros(numel(map.lines), n);
    for j = 1:numel(map.lines)
        dist(j,:) = abs(py - ((map.lines(j) - xh(2))/cos(xh(3)) - px*tan(xh(3))));
    end
    [dmin, idx] = min(dist, [], 1);
    for j = 1:numel(map.lines)
        m = idx == j & dmin < 0.12;
        if sum(m) < 8 || max(px(m)) - min(px(m)) < 0.1, continue; end
        cf = polyfit(px(m), py(m), 1);
        a = atan(-cf(1));
        ths(end+1) = a; ys(end+1) = map.lines(j) - cf(2)*cos(a); w(end+1) = sum(m); %#ok<AGROW>
    end
end
ok = double(~isempty(w));
if ok
    e  = sum(ys.*w)/sum(w) + p.lane_w/2;
    th = sum(ths.*w)/sum(w);
else
    e = 0; th = 0;
end
end

%% ================= 4. ULTRASONIC SENSOR =================
function d = sonar_read(q)
% One front-centre HC-SR04, computed from the TRUE pose.
p = params(); map = build_map(p, p.task);
d = p.us_max;
ox = q(1) + cos(q(3))*p.us_x - sin(q(3))*p.us_y;
oy = q(2) + sin(q(3))*p.us_x + cos(q(3))*p.us_y;
for a = linspace(-p.us_half, p.us_half, 9)          % rays inside the cone
    dx = cos(q(3) + a); dy = sin(q(3) + a);
    if abs(dx) < 1e-9, dx = 1e-9; end
    if abs(dy) < 1e-9, dy = 1e-9; end
    for i = 1:size(map.obs,1)                       % ray against each box
        o = map.obs(i,:);
        tx = sort(([o(1) o(2)] - ox)/dx);
        ty = sort(([o(3) o(4)] - oy)/dy);
        t0 = max(tx(1), ty(1)); t1 = min(tx(2), ty(2));
        if t1 >= t0 && t0 > 0, d = min(d, t0); end
    end
end
if d < p.us_max, d = d + 0.005*randn; end
end

%% ================= 5. SENSORS AND EKF =================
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

%% ================= 6. DECISION =================
function ref = decision_step(d, xh, t)
% FOLLOW / CHANGE lane logic. Uses ONLY the sonar readings and the estimate.
% ref = [y_ref; heading_ref; turn_rate_feedforward; speed]
persistent state lane count x0
p = params(); dt = 0.05;
if isempty(state) || t < dt/2
    state = 1; lane = 1; count = 0; x0 = 0;      % state 1=FOLLOW, 2=CHANGE
end
yc = [-p.lane_w/2, p.lane_w/2];                  % lane centres: right, left
range = min(d);

if state == 1
    if range < p.detect_dist, count = count + 1; else, count = 0; end
    if count >= p.detect_n
        state = 2; count = 0; x0 = xh(1);
        lane = 3 - lane;                         % 1 <-> 2
    end
elseif xh(1) - x0 >= p.change_len
    state = 1;
end

v = p.v_ref;
y_ref = yc(lane); psi = 0; w_ff = 0;
if state == 2                                    % smooth 5th order curve
    s = (xh(1) + v*p.tau_motor - x0)/p.change_len;
    s = max(0, min(1, s));
    y_old = yc(3 - lane); D = yc(lane) - y_old;
    y_ref = y_old + D*(10*s^3 - 15*s^4 + 6*s^5);
    dy  = D*(30*s^2 - 60*s^3 + 30*s^4)/p.change_len;
    ddy = D*(60*s - 180*s^2 + 120*s^3)/p.change_len^2;
    psi = atan(dy);
    w_ff = v*cos(psi)*ddy/(1 + dy^2);
end
if (state == 1 && range < p.stop_dist) || xh(1) >= p.x_finish, v = 0; end
ref = [y_ref; psi; w_ff; v];
end

%% ================= 7. CHECK RESULTS =================
function check_run(out)
p = params(); map = build_map(p, p.task);
q = out.q_log; if ndims(q) == 3, q = squeeze(q).'; end
d = out.d_log; if ndims(d) == 3, d = squeeze(d).'; end

figure;
subplot(2,1,1); hold on; grid on
for y = map.lines, plot([-0.3 11], [y y], 'k', 'LineWidth', 3); end
for i = 1:size(map.obs,1)
    o = map.obs(i,:); patch(o([1 2 2 1]), o([3 3 4 4]), [0.8 0.5 0.2]);
end
plot(q(:,1), q(:,2), 'b', 'LineWidth', 1.5);
ylim([-0.5 0.5]); xlabel('x [m]'); ylabel('y [m]'); title('True path');
subplot(2,1,2); plot((0:size(d,1)-1)*0.05, min(d,[],2), 'LineWidth', 1.2); grid on
xlabel('t [s]'); ylabel('closest sonar [m]');

% wheels on tape
c = cos(q(:,3)); s = sin(q(:,3));
wx = [-p.r p.r];
on_outer = false(size(q,1),1); on_mid = on_outer;
for side = [-1 1]
    for k = 1:2
        yw = q(:,2) + s*wx(k) + c*side*p.track/2;
        for y = map.lines
            hit = abs(yw - y) <= (p.tape_w + p.wheel_w)/2;
            if y == 0 && p.task == 2, on_mid = on_mid | hit;
            else, on_outer = on_outer | hit; end
        end
    end
end
% body against obstacles
[bx, by] = meshgrid(linspace(-p.body_L/2, p.body_L/2, 15) + p.body_x, ...
                    linspace(-p.body_W/2, p.body_W/2, 15));
crash = false;
for k = 1:10:size(q,1)
    X = q(k,1) + c(k)*bx - s(k)*by;  Y = q(k,2) + s(k)*bx + c(k)*by;
    for i = 1:size(map.obs,1)
        o = map.obs(i,:);
        crash = crash || any(X(:)>=o(1) & X(:)<=o(2) & Y(:)>=o(3) & Y(:)<=o(4));
    end
end
fprintf('Collision: %d\n', crash);
fprintf('Outer tape touches: %d\n', sum(diff([0; on_outer]) == 1));
fprintf('Middle tape crossings (wheel events): %d\n', sum(diff([0; on_mid]) == 1));
fprintf('Final position: x = %.2f m, y = %.2f m\n', q(end,1), q(end,2));
i10 = find(q(:,1) >= p.track_len, 1);
if isempty(i10), disp('Did not reach 10 m');
else, fprintf('Time to 10 m: %.1f s\n', out.tout(i10)); end
end

%% ================= 8. ANIMATION =================
function animate_run(out)
p = params(); map = build_map(p, p.task);
q = out.q_log; if ndims(q) == 3, q = squeeze(q).'; end
t = out.tout;
tq = 0:0.1:t(end);                              % 10 frames per second
Q = interp1(t, q, tq);
last = find(Q(:,1) >= Q(end,1) - 0.005, 1);     % cut after the robot stops
Q = Q(1:last,:); tq = tq(1:last);

fig = figure('Color', 'w', 'Position', [100 100 1000 420]);
hold on; axis equal; box on
for y = map.lines
    patch([-0.3 11 11 -0.3], y + p.tape_w/2*[-1 -1 1 1], 'k');
end
for i = 1:size(map.obs,1)
    o = map.obs(i,:); patch(o([1 2 2 1]), o([3 3 4 4]), [0.8 0.5 0.2]);
end
bx = p.body_x + p.body_L/2*[-1 1 1 -1];  by = p.body_W/2*[-1 -1 1 1];
wx = p.r*[-1 1 1 -1];                    wy = p.wheel_w/2*[-1 -1 1 1];
ang = linspace(-p.us_half, p.us_half, 8);
sx = [p.us_x, p.us_x + 0.8*cos(ang)];    sy = [0, 0.8*sin(ang)];  % drawn 0.8 m long

beam  = patch(sx, sy, [0.3 0.7 0.3], 'FaceAlpha', 0.2, 'EdgeColor', 'none');
body  = patch(bx, by, [0.4 0.6 0.9]);
wheel = [patch(wx, wy, 'k'), patch(wx, wy, 'k')];
trail = plot(0, 0, 'b');

save_video = exist('VideoWriter') > 0;
if save_video
    vid = VideoWriter(sprintf('task%d.mp4', p.task), 'MPEG-4');
    vid.FrameRate = 10; open(vid);
end
for k = 1:numel(tq)
    c = cos(Q(k,3)); s = sin(Q(k,3));
    X = @(a,b) Q(k,1) + c*a - s*b;  Y = @(a,b) Q(k,2) + s*a + c*b;
    set(body, 'XData', X(bx,by), 'YData', Y(bx,by));
    set(beam, 'XData', X(sx,sy), 'YData', Y(sx,sy));
    for j = 1:2
        off = wy + (2*j - 3)*p.track/2;
        set(wheel(j), 'XData', X(wx,off), 'YData', Y(wx,off));
    end
    set(trail, 'XData', Q(1:k,1), 'YData', Q(1:k,2));
    xlim(Q(k,1) + [-0.5 1.8]); ylim([-0.55 0.55]);
    title(sprintf('Task %d   t = %.1f s', p.task, tq(k)));
    drawnow
    if save_video, writeVideo(vid, getframe(fig)); end
end
if save_video, close(vid); fprintf('Saved task%d.mp4\n', p.task); end
end

%% ================= 9. URDF ROBOT IN 3D =================
function urdf_view(out)
% Needs Robotics System Toolbox, and robot.urdf + meshes folder next to this file.
% It only DISPLAYS the simulated motion; it does not change the physics.
p = params(); map = build_map(p, p.task);
robot = importrobot('robot.urdf');
robot.DataFormat = 'row';
cfg = homeConfiguration(robot);                 % [left wheel, right wheel]

if nargin < 1                                   % no run yet: show at the start
    Q = [0, -p.lane_w/2, 0]; tq = 0;
else
    q = out.q_log; if ndims(q) == 3, q = squeeze(q).'; end
    tq = 0:0.1:out.tout(end);
    Q = interp1(out.tout, q, tq);
    last = find(Q(:,1) >= Q(end,1) - 0.005, 1); % cut after the robot stops
    Q = Q(1:last,:); tq = tq(1:last);
end
% wheel angles from the distance each wheel has rolled
ds = [0; hypot(diff(Q(:,1)), diff(Q(:,2)))];
dth = [0; diff(Q(:,3))];
wheels = cumsum([ds - dth*p.track/2, ds + dth*p.track/2])/p.r;

fig = figure('Color', 'w', 'Position', [100 100 1000 600]);
ax = axes(fig); hold(ax, 'on');
for y = map.lines                               % tape on the floor
    patch(ax, [-0.3 11 11 -0.3], y + p.tape_w/2*[-1 -1 1 1], 0.001*[1 1 1 1], 'k');
end
for i = 1:size(map.obs,1)                       % obstacles as 20 cm boxes
    o = map.obs(i,:);
    V = [o([1 2 2 1 1 2 2 1])', o([3 3 4 4 3 3 4 4])', 0.2*[0 0 0 0 1 1 1 1]'];
    F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', [0.8 0.5 0.2]);
end

video = nargin > 0;
if video
    vid = VideoWriter(sprintf('task%d_3d.mp4', p.task), 'MPEG-4');
    vid.FrameRate = 10; open(vid);
end
for k = 1:numel(tq)
    n = min(numel(cfg), 2); cfg(1:n) = wheels(k,1:n);
    show(robot, cfg, 'Parent', ax, 'Position', [Q(k,1) Q(k,2) 0 Q(k,3)], ...
         'Frames', 'off', 'PreservePlot', false, 'FastUpdate', true);
    axis(ax, 'equal'); view(ax, -60, 30);
    xlim(ax, Q(k,1) + [-0.6 1.4]); ylim(ax, [-0.6 0.6]); zlim(ax, [0 0.5]);
    title(ax, sprintf('t = %.1f s', tq(k)));
    drawnow
    if video, writeVideo(vid, getframe(fig)); end
end
if video, close(vid); fprintf('Saved task%d_3d.mp4\n', p.task); end
end