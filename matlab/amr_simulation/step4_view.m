% Shows what the camera sees and what the detector finds, at one pose.
clear; close all; clc
p = params();
q = [1; -p.lane_w/2 + 0.03; deg2rad(5)];      % try other poses here
[e, th, ok, dbg] = camera_lane(q);

figure('Position', [100 100 1000 400]);
subplot(1,2,1); imagesc(dbg.I, [0 1]); colormap(gray); axis image
title('Camera image');
subplot(1,2,2); hold on; grid on; axis equal
plot(-dbg.L(:,2), dbg.L(:,1), 'r.', -dbg.R(:,2), dbg.R(:,1), 'b.');
xlabel('right of robot [m]'); ylabel('ahead [m]');
title('Detected points on the floor (red = left, blue = right)');

fprintf('            true     camera\n');
fprintf('offset  %6.1f cm  %6.1f cm\n', 100*(q(2)+p.lane_w/2), 100*e);
fprintf('heading %6.1f deg %6.1f deg\n', rad2deg(q(3)), rad2deg(th));
