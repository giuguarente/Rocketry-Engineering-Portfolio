%tvc simulation
%two-axis tilt and vertical motion
fprintf('Direct start | %s\n',mfilename('fullpath'));
openScopes = true;
p = struct;
p.mass = 0.700;                  % kg
p.length = 0.950;                % m
p.diameter = 0.050;              % m
p.arm = 0.420;                   % m
p.drag = 0.550;
p.Kp = 0.288;
p.Ki = 0.024;
p.Kd = 0.086400;
p.lag = 0.050;                   % s
p.travelDeg = 5;                 % deg
p.rateDeg = 90;                  % deg/s
p.side = [0.240 -0.150];         % N
p.start = 1.100;                 % s
p.duration = 0.300;              % s
p.compare = true;

p.braking = true;
p.fuel = 0.027600;               % kg
p = flightParameters(p);
load_system('simulink');
mdl = 'TVC_simulation'; n = 1;
while bdIsLoaded(mdl) || exist([mdl '.slx'],'file') || exist([mdl '.mdl'],'file')
    n=n+1; mdl=sprintf('TVC_simulation_%d',n);
end
new_system(mdl);
assignin(get_param(mdl,'ModelWorkspace'),'p',p);
set_param(mdl,'Solver','ode45','StopTime',sprintf('%.3f',p.stop),'MaxStep','0.002', ...
    'RelTol','1e-6','ReturnWorkspaceOutputs','on');
B = @(lib,name,pos,varargin) add_block(['simulink/' lib],[mdl '/' name], ...
    'Position',pos,varargin{:});
C = @(src,dst) add_line(mdl,[src '/1'],dst,'autorouting','on');
B('Sources/From Workspace','motor 1 - TSP E12-0',[140 15 275 45],'VariableName','p.motor1');
B('Sources/From Workspace','motor 2 - TSP E12-0',[140 80 275 110],'VariableName','p.motor2');
B('Math Operations/Sum','thrust',[355 35 390 85],'Inputs','++','IconShape','rectangular');
C('motor 1 - TSP E12-0','thrust/1'); C('motor 2 - TSP E12-0','thrust/2');
set_param([mdl '/motor 1 - TSP E12-0'],'AttributesFormatString','ascent (N)');
if p.braking, caption='braking (N)'; else, caption='braking disabled'; end
set_param([mdl '/motor 2 - TSP E12-0'],'AttributesFormatString',caption);
B('Math Operations/Gain','arm',[505 25 565 60],'Gain','p.arm');
C('thrust','arm/1');
B('Sources/From Workspace','side load',[660 25 775 60],'VariableName','p.pulse');
B('Sources/Constant','vertical',[20 25 85 60],'Value','0');
B('Signal Routing/Mux','signals',[1060 170 1065 490],'Inputs','12');
names = {'x','y'};
for j=1:2
    a=names{j}; y=200+210*(j-1);
    err=['error ' a]; pid=['PID ' a]; servo=['TVC servo ' a];
    rate=['speed limit ' a]; torque=['torque ' a]; gust=['load ' a];
    net=['sum ' a]; body=['tilt ' a];
    B('Math Operations/Sum',err,[115 y 145 y+35],'Inputs','+-');
    B('Continuous/PID Controller',pid,[190 y 275 y+35], ...
        'P','p.Kp/p.scale','I','p.Ki/p.scale','D','p.Kd/p.scale','N','35', ...
        'LimitOutput','on','UpperSaturationLimit','p.limit', ...
        'LowerSaturationLimit','-p.limit','AntiWindupMode','clamping');
    B('Continuous/Transfer Fcn',servo,[320 y 420 y+35], ...
        'Numerator','1','Denominator','[p.lag 1]');
    B('Discontinuities/Rate Limiter',rate,[465 y 515 y+35], ...
        'RisingSlewLimit','p.speed','FallingSlewLimit','-p.speed');
    B('Math Operations/Product',torque,[575 y 610 y+35],'Inputs','**');
    B('Math Operations/Gain',gust,[665 y-65 750 y-30], ...
        'Gain',sprintf('p.moment(%d)',j));
    B('Math Operations/Sum',net,[785 y 815 y+35],'Inputs','++');
    B('Continuous/Transfer Fcn',body,[870 y 965 y+35], ...
        'Numerator','1','Denominator','[p.J 0 0]');
    C('vertical',[err '/1']); C(body,[err '/2']); C(err,[pid '/1']);
    C(pid,[servo '/1']); C(servo,[rate '/1']); C(rate,[torque '/1']);
    C('arm',[torque '/2']); C('side load',[gust '/1']);
    C(torque,[net '/1']); C(gust,[net '/2']); C(net,[body '/1']);
    C(body,sprintf('signals/%d',j)); C(pid,sprintf('signals/%d',j+2));
    C(rate,sprintf('signals/%d',j+4));
end
B('Math Operations/Gain','mass flow',[35 560 125 595],'Gain','-p.fuel/p.impulse');
B('Continuous/Integrator','mass',[165 560 205 595],'InitialCondition','p.mass');
C('thrust','mass flow/1'); C('mass flow','mass/1');
B('Signal Routing/Mux','angles',[65 640 70 740],'Inputs','4');
C('tilt x','angles/1'); C('speed limit x','angles/2');
C('tilt y','angles/3'); C('speed limit y','angles/4');
B('User-Defined Functions/Fcn','upward fraction',[110 670 240 710], ...
    'Expr','cos(sqrt((u(1)-u(2))^2+(u(3)-u(4))^2))');
C('angles','upward fraction/1');
B('Math Operations/Product','vertical thrust',[280 615 315 660],'Inputs','**');
C('thrust','vertical thrust/1'); C('upward fraction','vertical thrust/2');
B('User-Defined Functions/Fcn','signed speed squared',[140 800 260 835],'Expr','u*abs(u)');
B('Math Operations/Gain','drag',[305 800 370 835],'Gain','p.dragFactor');
B('Math Operations/Sum','net force',[405 620 440 670],'Inputs','+-');
C('vertical thrust','net force/1'); C('signed speed squared','drag/1'); C('drag','net force/2');
B('Math Operations/Product','force per mass',[480 620 515 670],'Inputs','*/');
C('net force','force per mass/1'); C('mass','force per mass/2');
B('Sources/Constant','gravity',[470 730 540 760],'Value','p.g');
B('Math Operations/Sum','free acceleration',[565 625 600 665],'Inputs','+-');
C('force per mass','free acceleration/1'); C('gravity','free acceleration/2');
B('Sources/Step','liftoff',[575 540 615 575],'Time','p.release','Before','0','After','1');
B('Math Operations/Product','acceleration',[660 625 700 665],'Inputs','**');
C('free acceleration','acceleration/1'); C('liftoff','acceleration/2');
B('Continuous/Integrator','velocity',[835 625 875 665]);
B('Continuous/Integrator','altitude',[1010 625 1050 665]);
C('acceleration','velocity/1'); C('velocity','altitude/1');
C('velocity','signed speed squared/1');
B('Sources/Constant','ground',[1080 705 1120 735],'Value','0');
B('Logic and Bit Operations/Relational Operator','below ground',[1140 620 1180 675],'Operator','<');
B('Sinks/Stop Simulation','end flight',[1230 625 1270 665]);
C('altitude','below ground/1'); C('ground','below ground/2'); C('below ground','end flight/1');
quantity={'acceleration','velocity','altitude'};
units={'m/s^2','m/s','m'};
for j=1:3
    x=650+175*(j-1);
    name=[quantity{j} ' scope'];
    B('Sinks/Scope',name,[x 745 x+60 790],'AttributesFormatString',units{j});
    C(quantity{j},[name '/1']);
end
extra={'altitude','velocity','acceleration','mass','motor 1 - TSP E12-0','motor 2 - TSP E12-0'};
for j=1:6, C(extra{j},sprintf('signals/%d',6+j)); end
B('Sinks/To Workspace','data',[1120 310 1210 350], ...
    'VariableName','trace','SaveFormat','Timeseries','MaxDataPoints','inf');
C('signals','data/1');
set_param(mdl,'SimulationCommand','update');
save_system(mdl,fullfile(pwd,[mdl '.slx']));
open_system(mdl); set_param(mdl,'ZoomFactor','FitSystem');

if openScopes
    for j=1:3, open_system([mdl '/' quantity{j} ' scope']); end
end
result = sim(mdl);
flight = readFlight(result.trace,p);
showFlight(flight,p);

function p = flightParameters(p)
assert(all(structfun(@(v)all(isfinite(v(:))),p)),'Use finite values.');
assert(all([p.mass-2*p.fuel p.length p.diameter p.arm p.lag p.travelDeg ...
    p.rateDeg p.duration p.fuel]>0) && p.start>=0 && p.drag>=0 && ...
    numel(p.side)==2 && ismember(p.braking,[0 1]),'Check dimensions, times and motor settings.');
p.J=p.mass*p.length^2/12;
p.limit=deg2rad(p.travelDeg);
p.speed=deg2rad(p.rateDeg);
[p.time,p.force] = motorCurve();
p.F = 12;
p.burn = p.time(end);
p.impulse = trapz(p.time,p.force);

p.rho = 1.225;                   % kg/m^3
p.g = 9.806650;                   % m/s^2
p.scale = p.F*p.arm;
p.dragFactor = 0.5*p.rho*p.drag*pi*p.diameter^2/4;
p.moment = 0.150*[-p.side(2) p.side(1)];
assert(p.mass>2*p.fuel && p.lag>0 && p.J>0 && p.arm>0);
[p.release,p.second] = verticalCase(p);
p.stop = p.second+p.burn+3;
t = (0:0.001:p.stop)';
p.motor1 = [t interp1(p.time,p.force,t,'linear',0)];
p.motor2 = [t p.braking*interp1(p.time,p.force,t-p.second,'linear',0)];
p.pulse = [t double(t>=p.start & t<p.start+p.duration)];
end

function [release,start] = verticalCase(p)
dt=0.001;
u=0:dt:p.burn;
force=interp1(p.time,p.force,u);
used=p.fuel*cumtrapz(u,force)/p.impulse;
release=u(find(force>(p.mass-used)*p.g,1));
assert(~isempty(release),'No liftoff with these values.');
drag=0.5*p.rho*p.drag*pi*p.diameter^2/4;
lo=1; hi=round(30/dt);
while hi-lo>1
    mid=floor((lo+hi)/2);
    gap=zeros(1,mid);
    T=[force gap force];
    M=p.mass-[used p.fuel+gap p.fuel+used];
    h=0; v=0; closest=inf;
    for n=1:numel(T)-1
        if (n-1)*dt<release-1e-10, continue; end
        a=(T(n)-drag*v*abs(v))/M(n)-p.g;
        next=v+a*dt;
        b=(T(n+1)-drag*next*abs(next))/M(n+1)-p.g;
        h=h+dt*(v+next)/2;
        v=v+dt*(a+b)/2;
        if n>numel(force)+mid, closest=min(closest,h); end
    end
    if closest>0.05, lo=mid; else, hi=mid; end
end
start=(numel(force)+lo)*dt;
end

function [time,force]=motorCurve()
% s, N
curve=[ ...
0 0 ; 0.028 0.216 ; 0.063 0.431 ; 0.103 0.647 ; 0.151 1.078; ...
0.182 1.509 ; 0.218 2.047 ; 0.258 3.017 ; 0.289 3.987 ; 0.329 5.28; ...
0.361 7.112 ; 0.385 8.944 ; 0.412 10.776 ; 0.432 12.823 ; 0.448 14.655; ...
0.46 16.272 ; 0.468 17.457 ; 0.48 19.828 ; 0.484 20.797 ; 0.492 22.091; ...
0.504 24.353 ; 0.519 25.97 ; 0.531 27.371 ; 0.535 28.341 ; 0.555 27.586; ...
0.559 25.647 ; 0.571 23.276 ; 0.579 22.198 ; 0.595 21.875 ; 0.615 21.228; ...
0.63 19.935 ; 0.65 18.427 ; 0.678 17.026 ; 0.71 15.948 ; 0.749 14.978; ...
0.797 13.901 ; 0.833 13.578 ; 0.876 13.362 ; 0.924 13.362 ; 0.967 12.608; ...
0.999 11.961 ; 1.039 11.207 ; 1.106 11.099 ; 1.193 11.207 ; 1.249 11.207; ...
1.312 11.099 ; 1.376 11.422 ; 1.435 11.422 ; 1.483 11.207 ; 1.55 11.315; ...
1.63 10.776 ; 1.741 10.884 ; 1.836 10.884 ; 1.891 11.207 ; 1.907 11.638; ...
1.943 11.099 ; 1.998 11.099 ; 2.078 10.991 ; 2.094 11.53 ; 2.197 11.53; ...
2.224 11.099 ; 2.276 11.099 ; 2.355 11.099 ; 2.407 11.422 ; 2.47 11.422; ...
2.526 11.53 ; 2.581 11.315 ; 2.665 11.53 ; 2.696 11.315 ; 2.732 11.53; ...
2.795 11.746 ; 2.847 11.53 ; 2.93 11.53 ; 2.994 11.853 ; 3.033 11.746; ...
3.081 11.853 ; 3.125 11.961 ; 3.18 11.961 ; 3.275 11.746 ; 3.319 10.56; ...
3.37 9.052 ; 3.414 6.573 ; 3.446 4.095 ; 3.481 1.832 ; 3.505 0.431; ...
3.545 0.0];
time=curve(:,1).';force=curve(:,2).';
end

function showFlight(data,p)
t=data.Time_s; h=data.Height_m; [peak,k]=max(h);
fprintf('Final vertical speed %.3f m/s. Final thrust %.3f N.\n',data.Vu(end),data.Thrust_N(end));
if h(end)==0 && data.Thrust_N(end)>data.Mass_kg(end)*p.g
    warning('Ground contact under thrust. A rebound is possible.');
end
fig=figure('Name','Twin motor flight','NumberTitle','off','Color','w',...
    'Units','normalized','Position',[.18 .15 .64 .68]);
ax=axes('Parent',fig,'Position',[.06 .18 .27 .70]);
hold(ax,'on'); view(ax,-32,5); axis(ax,'equal');
xlim(ax,[-.5 .5]);ylim(ax,[-.5 .5]);zlim(ax,[-.85 .85]);
set(ax,'XTick',[],'YTick',[],'ZGrid','on','Box','off');
tiltLabel=title(ax,'Tilt 0.00 deg');
plot3(ax,[0 0],[0 0],[-.73 .73],'--','Color',[.42 .42 .42],'LineWidth',1.2);
axisLine=plot3(ax,[0 0],[0 0],[0 .70],'Color',[.73 .31 .11],'LineWidth',2);
text(ax,0,0,.76,'Vertical','HorizontalAlignment','center','FontSize',9);
vehicle=hgtransform('Parent',ax);
r=p.diameter/2; L=p.length;
shell(vehicle,[r r],[0 .8*L],[.68 .71 .72]);
shell(vehicle,[r .75*r 0],[.8*L .9*L L],[.18 .21 .23]);
shell(vehicle,[r r]*1.01,[.67 .71]*L,[.20 .22 .24]);
nozzle=hgtransform('Parent',vehicle);
plume=shell(nozzle,[.016 0],[0 -.11],[.87 .52 .20]);
camlight(ax,'headlight');lighting(ax,'gouraud');
ground=patch('Parent',ax,'XData',[-.5 .5 .5 -.5],'YData',[-.5 -.5 .5 .5],...
    'ZData',zeros(1,4),'FaceColor',[.88 .89 .88],'EdgeColor','none');
chart=axes('Parent',fig,'Position',[.41 .28 .54 .55]);
plot(chart,t,h,'Color',[.22 .27 .30],'LineWidth',1.8);hold(chart,'on');
xlim(chart,[0 t(end)]);ylim(chart,[0 1.12*peak]);grid(chart,'on');
xlabel(chart,'Time (s)');ylabel(chart,'Height (m)');
title(chart,sprintf('Peak %.3f m    /    %.3f s',peak,t(k)));
if p.braking && p.second<t(end), xline(chart,p.second,':','Braking'); end
point=plot(chart,0,0,'o','MarkerSize',7,'MarkerFaceColor','k','Color','k');
status=uicontrol(fig,'Style','text','Units','normalized','Position',[.34 .10 .65 .08], ...
    'BackgroundColor','w','FontSize',11);
button=uicontrol(fig,'Style','togglebutton','Units','normalized','Position',[.06 .04 .13 .055], ...
    'String','Play','Callback',@play);
slider=uicontrol(fig,'Style','slider','Units','normalized','Position',[.22 .04 .73 .055], ...
    'Min',0,'Max',t(end),'Value',0,'Callback',@seek);
zoomTilt=uicontrol(fig,'Style','checkbox','Units','normalized','Position',[.055 .115 .26 .05], ...
    'BackgroundColor','w','String','Show small tilts at 8x','Callback',@(~,~)drawFrame(slider.Value));
drawFrame(0);
    function seek(~,~)
        button.Value=0;button.String='Play';drawFrame(slider.Value);
    end
    function play(~,~)
        if ~button.Value, return; end
        button.String='Pause'; offset=slider.Value;
        if offset>=t(end), offset=0; end
        timer=tic;
        while isgraphics(fig) && button.Value
            current=min(t(end),offset+toc(timer));
            drawFrame(current);drawnow;
            if current>=t(end), break; end
            pause(.02)
        end
        if isgraphics(fig),button.Value=0;button.String='Play';end
    end
    function drawFrame(seconds)
        [~,i]=min(abs(t-seconds));slider.Value=t(i);
        theta=hypot(data.TiltX(i),data.TiltY(i));
        tilt=rad2deg(theta); scale=1;
        if zoomTilt.Value && tilt>0 && tilt<45, scale=min(8,45/tilt); end
        tiltLabel.String=sprintf('Tilt %.3f%c',tilt,176);
        if scale>1
            tiltLabel.String=sprintf('Tilt %.3f%c  (view %.1fx)',tilt,176,scale);
        end
        R=eye(3);
        if theta>0
            x=data.TiltX(i)/theta; y=data.TiltY(i)/theta;
            K=[0 0 y;0 0 -x;-y x 0];
            R=eye(3)+sin(theta*scale)*K+(1-cos(theta*scale))*K*K;
        end
        center=h(i)+L/2;
        vehicle.Matrix=[R -R(:,3)*L/2;0 0 0 1];
        tip=.70*R(:,3);
        set(axisLine,'XData',[0 tip(1)],'YData',[0 tip(2)],'ZData',[0 tip(3)]);
        a=data.ServoA_rad(i); b=data.ServoB_rad(i);
        Ry=[cos(b) 0 -sin(b);0 1 0;sin(b) 0 cos(b)];
        Rx=[1 0 0;0 cos(a) sin(a);0 -sin(a) cos(a)];
        nozzle.Matrix=[Rx*Ry zeros(3,1);0 0 0 1];
        ground.ZData=-center*ones(1,4);
        marks=ceil(2*(center-.8)):floor(2*(center+.8));
        set(ax,'ZTick',marks/2-center,'ZTickLabel',compose('%.3f m',marks/2));
        plume.Visible='off'; phase='Coast';
        if data.Vu(i)<0, phase='Descent'; end
        if data.Thrust_N(i)>0
            plume.Visible='on';phase='Motor A';
            if t(i)>=p.second, phase='Motor B'; end
        end
        if t(i)<p.release, phase='On pad'; end
        if data.Load(i)>0 && any(p.side), phase='Side load'; end
        if i==numel(t) && h(i)==0, phase='Ground contact'; end
        set(point,'XData',t(i),'YData',h(i));
        status.String=sprintf('%s   /   %.3f s   /   %.3f m   /   %+.3f m/s\nServo x  %+.3f%c       Servo y  %+.3f%c', ...
            phase,t(i),h(i),data.Vu(i),rad2deg(a),176,rad2deg(b),176);
    end
end
function h=shell(parent,radius,height,color)
[x,y,~]=cylinder(radius,48);
h=surface('Parent',parent,'XData',x,'YData',y,'ZData',repmat(height(:),1,size(x,2)), ...
    'EdgeColor','none','FaceColor',color);
end


function data = readFlight(log,p)
[t,ix]=unique(log.Time(:),'last');
v=squeeze(log.Data);
if size(v,1)~=numel(log.Time), v=v.'; end
v=v(ix,:); assert(size(v,2)==12 && all(isfinite(v(:))));
assert(max(max(abs(v(:,5:6))))<=p.limit+1e-5,'Servo travel exceeded.');
if v(end,7)<0
    f=v(end-1,7)/(v(end-1,7)-v(end,7));
    t(end)=t(end-1)+f*(t(end)-t(end-1));
    v(end,:)=v(end-1,:)+f*(v(end,:)-v(end-1,:));
    v(end,7)=0;
    if t(end)==t(end-1), t(end)=[]; v(end,:)=[]; end
else
    warning('Time limit reached before ground contact.');
end
pulse=interp1(p.pulse(:,1),p.pulse(:,2),t,'linear',0);
tilt=rad2deg(hypot(v(:,1),v(:,2)));
data=table(t,v(:,7),v(:,8),v(:,9),v(:,11)+v(:,12),v(:,10),tilt, ...
    v(:,1),v(:,2),v(:,5),v(:,6),pulse,v(:,11),v(:,12),'VariableNames', ...
    {'Time_s','Height_m','Vu','Acceleration_mps2','Thrust_N','Mass_kg','Tilt_deg', ...
    'TiltX','TiltY','ServoA_rad','ServoB_rad','Load','Motor1_N','Motor2_N'});
i=1:numel(t); k=numel(t);
figure('Name','PID and TVC','Color','w','NumberTitle','off');
subplot(2,1,1); plot(t(i),data.Tilt_deg,'k','LineWidth',1.5); hold on
if p.compare
    free=norm(p.moment)/p.J*cumtrapz(t,cumtrapz(t,pulse));
    plot(t(i),rad2deg(free(i)),'--','LineWidth',1.3);
    legend('PID on','PID off','Location','northwest');
end
xlim([0 min(p.burn,t(k))]); grid on; ylabel('Tilt (deg)'); title('First burn');
xline(p.start,':','Load on','HandleVisibility','off');
xline(p.start+p.duration,':','Load off','HandleVisibility','off');
subplot(2,1,2);
plot(t(i),rad2deg(v(i,3:4)),'--',t(i),rad2deg(v(i,5:6)),'LineWidth',1.2);
legend('Command x','Command y','Servo x','Servo y');
xlabel('Time (s)'); ylabel('Angle (deg)'); grid on
end
