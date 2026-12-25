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
p.task        = 1;            % 1 = lane following, 2 = obstacle avoidance
p.detect_dist = 1.0;          % closer than this -> change lane [m]
p.detect_n    = 3;            % readings in a row needed
p.change_len  = 0.9;          % distance used to change lane [m]
p.stop_dist   = 0.12;         % emergency stop [m]
p.x_finish    = 10.5;         % stop when the ESTIMATED distance reaches this
end
