% Run AFTER simulating: how good are the estimate and the driving?
p = params();
q = out.q_log;    if ndims(q) == 3, q = squeeze(q).'; end
h = out.xhat_log; if ndims(h) == 3, h = squeeze(h).'; end
th_ = (0:size(h,1)-1)'*0.02;                 % estimator times
qs = interp1(out.tout, q, th_);              % truth at those times
err = h - qs;

figure;
subplot(3,1,1); plot(qs(:,1), qs(:,2), 'b', h(:,1), h(:,2), 'r--'); grid on
ylim([-0.3 -0.1]); xlabel('x [m]'); ylabel('y [m]'); legend('true', 'estimate');
subplot(3,1,2); plot(th_, 1000*err(:,2)); grid on; ylabel('y error [mm]');
subplot(3,1,3); plot(th_, 100*err(:,1)); grid on
ylabel('x error [cm]'); xlabel('t [s]');

yl = q(:,2) + p.track/2*cos(q(:,3));  yr = q(:,2) - p.track/2*cos(q(:,3));
gap = min(min(-p.tape_w/2 - (yl + p.wheel_w/2)), ...
          min((yr - p.wheel_w/2) - (-p.lane_w + p.tape_w/2)));
fprintf('Smallest wheel-to-tape gap: %.1f cm\n', 100*gap);
fprintf('Estimate error, y (RMS):       %.1f mm\n', 1000*sqrt(mean(err(:,2).^2)));
fprintf('Estimate error, heading (RMS): %.2f deg\n', rad2deg(sqrt(mean(err(:,3).^2))));
fprintf('Estimate error, x at the end:  %.1f cm\n', 100*err(end,1));
