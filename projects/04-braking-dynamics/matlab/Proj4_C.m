clc;
clear;
close all;

%Parameters
a=1.2194;
b=1.4496;
L=a+b;
h=0.53;
M=1080;
n=1;%passengers
M=M+75*n;
g=9.81;
W=M*g;
mu1=0.8;
mu2=0.3;

%% Forces

%Front and Rear Axle Static Load
wfs=b*M*g/L;
wrs=a*M*g/L;

%Deceleration
Dx=0:0.001:g;

%Load on each Axle
wf=wfs+Dx*M*h/L;
wr=wrs-Dx*M*h/L;

% Maximum Brake Froce
Fxmf=mu1.*wf;
Fxmr=mu1.*wr;
Fxmf2=mu2.*wf;
Fxmr2=mu2.*wr;

Fxf=Dx.*M-Fxmr;
Fxr=Dx.*M-Fxmf;
Fxf2=Dx.*M-Fxmr2;
Fxr2=Dx.*M-Fxmf2;

% plot(Dx,Fxmf,'DisplayName', 'Fxmf')
% hold on;
% plot(Dx,Fxmr,'DisplayName', 'Fxmr')
% xlabel('Dx(m/s^2)')
% ylabel('F(N)')
% title('for mu=0.8')
% legend;
% 
% figure;
% plot(Dx,Fxmf2,'DisplayName', 'Fxmf')
% hold on;
% plot(Dx,Fxmr2,'DisplayName', 'Fxmr')
% xlabel('Dx(m/s^2)')
% ylabel('F(N)')
% title('for mu=0.3')
% legend;

%% A) Brake Proportioning

%intersection point
Fxfi=mu1*(wfs+mu1*W*h/L);
Fxri=mu1*(wrs-mu1*W*h/L);
Fxfi2=mu2*(wfs+mu2*W*h/L);
Fxri2=mu2*(wrs-mu2*W*h/L);

%xmf&r lines
B_r=mu1*wrs/(1+mu1*h/L);
B_f=mu1*wfs/(1-mu1*h/L);
slope_Fxmr = -mu1*h/L/(1+mu1*h/L);
slope_Fxmf = mu1*h/L/(1-mu1*h/L);
x=0:0.1:Fxri;
x2=Fxri:0.1:(mu1*wrs/(1+mu1*h/L));
y1=slope_Fxmf*x+B_f;
y2=(1/slope_Fxmr)*x2-B_r*(1/slope_Fxmr);

B_r2=mu2*wrs/(1+mu2*h/L);
B_f2=mu2*wfs/(1-mu2*h/L);
slope_Fxmr2 = -mu2*h/L/(1+mu2*h/L);
slope_Fxmf2 = mu2*h/L/(1-mu2*h/L);
x4=0:0.1:Fxri2;
x5=Fxri2:0.1:(mu2*wrs/(1+mu2*h/L));
y4=slope_Fxmf2*x4+B_f2;
y5=(1/slope_Fxmr2)*x5-B_r2*(1/slope_Fxmr2);

%% for standard of ece R13
D=round(g*(0.1+0.7*(mu1-0.2))/0.001)*0.001;% relation according to ece r13
[~, index_D] = min(abs(Dx - D));
F1f = Fxmf(index_D);
F2r = Fxmr(index_D);
F1r=D*M-F1f;
F2f=D*M-F2r;
x3=F1r:0.1:F2r;
slop_standard=(F2f-F1f)/(F2r-F1r);
y_standard=slop_standard*x3+(F2f-F2r*slop_standard);

D2=round(g*(0.1+0.7*(mu2-0.2))/0.001)*0.001;% relation according to ece r13
[~, index_D2] = min(abs(Dx - D2));
F1f2 = Fxmf2(index_D2);
F2r2 = Fxmr2(index_D2);
F1r2=D2*M-F1f2;
F2f2=D2*M-F2r2;
x6=F1r2:0.1:F2r2;
slop_standard2=(F2f2-F1f2)/(F2r2-F1r2);
y_standard2=slop_standard2*x6+(F2f2-F2r2*slop_standard2);

%% Braking Performance
xs1=Fxri2:0.01:Fxri;
xs2=0:0.01:Fxri2;
slope_system=(Fxfi-Fxfi2)/(Fxri-Fxri2);
B=(Fxfi-slope_system*Fxri);
y3=slope_system*xs1+B;

slope_system2=Fxfi2/Fxri2;
y6=slope_system2*xs2;
proportion1=1/slope_system2;
proportion2=1/slope_system;

%% Plot

%plot(Fxr,Fxf,'DisplayName', 'System Brake')
axis equal;
hold on;
plot(x,y1,'k','DisplayName', 'Front Lockup')
plot(x2,y2,'g','DisplayName', 'Rear Lockup')
plot(x3,y_standard,'r','DisplayName', 'ECER13 Standard, Dx='+string(D))

plot(x4,y4,'k','DisplayName', 'Front Lockup')
plot(x5,y5,'g','DisplayName', 'Rear Lockup')
plot(x6,y_standard2,'r','DisplayName', 'ECER13 Standard, Dx='+string(D2))

plot(xs1,y3,'b','DisplayName', 'Stage2 Proportioning Line')
plot(xs2,y6,'b','DisplayName', 'Stage1 Proportioning Line')

ylim([0, max(y1)*1.5]);
xlim([0, max(x2)*1.5]);
xlabel('Rear Brake Force(N)')
ylabel('Front Brake Force(N)')
title('Best Braking Performance for '+string(n)+' passenger')
legend;


%% Part C: idealized friction-limited stopping (level road, constant friction)
v = 100/3.6;
for mu = [mu1, mu2]
    Fx = mu*M*g;
    SD = v^2*M/(2*Fx);
    t = v*M/Fx;
    fprintf('Idealized stop at mu=%.1f: %.4f s, %.4f m\n', mu, t, SD);
end
