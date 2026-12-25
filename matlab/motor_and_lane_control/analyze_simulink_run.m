function m = analyze_simulink_run(L)
% ANALYZE_SIMULINK_RUN  Metrics + plots from mct_log (structure with time: x y th w v yref)
t=L.time; S=squeeze(L.signals.values); if size(S,1)~=numel(t), S=S.'; end
x=S(:,1); y=S(:,2); th=S(:,3); w=S(:,4); yr=S(:,6); YR=-0.224; YL=0.224;
mg=9; cl=9; BX=[3.9 4.1 -0.324 -0.124; 7.9 8.1 0.124 0.324];
for i=1:numel(t)
  if x(i)>1.5
    c=cos(th(i)); s=sin(th(i)); mg=min(mg, min(0.424-abs(y(i)+[-0.0445 0.0445]*s+[-0.125; 0.125]*c),[],'all'));
    for a=linspace(-0.12,0.18,7), for b=[-0.125 0.125]
      px=x(i)+a*c-b*s; py=y(i)+a*s+b*c;
      for j=1:2, cl=min(cl,hypot(max([BX(j,1)-px 0 px-BX(j,2)]),max([BX(j,3)-py 0 py-BX(j,4)]))); end
    end, end
  end
end
m1=x>2.25 & x<6.2; m2=x>6.25;
m.margin_cm=mg*100; m.box_clear_cm=cl*100; m.overshoot1_cm=max(0,max(y(m1))-YL)*100; m.overshoot2_cm=max(0,YR-min(y(m2)))*100;
m.final_err_mm=(y(end)-YR)*1000; m.x_end=x(end);
fprintf('min margin to outer tape: %.1f cm | min clearance to box: %.1f cm | overshoot: %.2f / %.2f cm | final lateral err: %.1f mm | x_end %.2f m\n',...
  m.margin_cm,m.box_clear_cm,m.overshoot1_cm,m.overshoot2_cm,m.final_err_mm,m.x_end);
figure('Name','MCT443 lane change'); subplot(2,1,1); plot(x,y,'b',x,yr,'r--'); hold on; grid on;
for j=1:2, rectangle('Position',[BX(j,1) BX(j,3) 0.2 0.2],'FaceColor',[.8 .3 .3]); end
yline(0.424,'k'); yline(-0.424,'k'); yline(0,'k:'); xlabel('x [m]'); ylabel('y [m]'); legend('robot','reference'); axis tight;
subplot(2,1,2); plot(t,w); grid on; xlabel('t [s]'); ylabel('\omega_{cmd} [rad/s]');
end
