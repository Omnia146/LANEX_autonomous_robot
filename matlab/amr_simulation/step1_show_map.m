% Run this file: it draws the whole track and a close-up of the start.
clear; close all; clc
p = params();
map = build_map(p, 2);

box = @(x1,x2,y1,y2,c) patch([x1 x2 x2 x1], [y1 y1 y2 y2], c);
figure('Position', [100 100 1100 650]);
for view_no = 1:2
    subplot(2,1,view_no); hold on; axis equal
    for y = map.lines                        % tape
        box(-0.3, p.track_len+0.5, y-p.tape_w/2, y+p.tape_w/2, 'k');
    end
    for i = 1:size(map.obs,1)                % obstacles
        o = map.obs(i,:); box(o(1), o(2), o(3), o(4), [0.8 0.5 0.2]);
    end
    y0 = map.lane_y(1);                      % robot at the start, right lane
    box(p.body_x-p.body_L/2, p.body_x+p.body_L/2, y0-p.body_W/2, y0+p.body_W/2, [0.4 0.6 0.9]);
    for side = [-1 1]
        yw = y0 + side*p.track/2;
        box(-p.r, p.r, yw-p.wheel_w/2, yw+p.wheel_w/2, [0.2 0.2 0.2]);
    end
    xlabel('x [m]'); ylabel('y [m]');
end
subplot(2,1,1); xlim([-0.3 10.5]); ylim([-0.6 0.6]); title('Task 2 track');
subplot(2,1,2); xlim([-0.2 1.3]);  ylim([-0.45 0.45]); title('Start, close-up');

margin = (p.lane_w - p.tape_w - (p.track + p.wheel_w))/2;
fprintf('Free space on each side of the robot: %.1f cm\n', 100*margin);
vhalf = atan(tan(p.cam_hfov/2) * p.img_h/p.img_w);
near = p.cam_x + p.cam_h/tan(p.cam_pitch + vhalf);
fprintf('Camera first sees the floor %.2f m ahead of the axle\n', near);
