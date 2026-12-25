% Run AFTER simulating: compares the camera with the truth.
p = params();
q = out.q_log;    if ndims(q) == 3, q = squeeze(q).'; end
c = out.cam_log;  if ndims(c) == 3, c = squeeze(c).'; end   % [e th ok]
tc = (0:size(c,1)-1)'*0.1;                                  % camera times
e_true  = interp1(out.tout, q(:,2), tc) + p.lane_w/2;
th_true = interp1(out.tout, q(:,3), tc);
good = c(:,3) == 1;

figure;
subplot(2,1,1); plot(tc, 100*e_true, 'k', tc, 100*c(:,1), 'r.'); grid on
ylabel('offset [cm]'); legend('true', 'camera');
subplot(2,1,2); plot(tc, rad2deg(th_true), 'k', tc, rad2deg(c(:,2)), 'r.'); grid on
ylabel('heading [deg]'); xlabel('t [s]');

fprintf('Frames with a lane: %d of %d\n', sum(good), numel(good));
fprintf('Offset error (RMS):  %.1f mm\n', 1000*sqrt(mean((c(good,1)-e_true(good)).^2)));
fprintf('Heading error (RMS): %.2f deg\n', rad2deg(sqrt(mean((c(good,2)-th_true(good)).^2))));
