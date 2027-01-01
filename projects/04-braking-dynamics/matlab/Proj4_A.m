clc; 
clear;
close all;

%% Parameters
a=1.2194;
b=1.4496;
L=a+b;
h=0.53;
M=1080;
%%
n=5;           %passengers
M=M+75*n;
%%
g=9.81;
W=M.*g;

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
% Fxmf=mu2.*wf;
% Fxmr=mu2.*wr;

Fxf=Dx.*M-Fxmr;
Fxr=Dx.*M-Fxmf;

% Plot F-D_x

plot(Dx,Fxmf,'DisplayName', 'Fxmf')
hold on;
plot(Dx,Fxmr,'DisplayName', 'Fxmr')
xlabel('Dx(m/s^2)')
ylabel('F(N)')
title('for mu=0.8')
legend;

% plot(Dx,Fxmf,'DisplayName', 'Fxmf')
% hold on;
% plot(Dx,Fxmr,'DisplayName', 'Fxmr')
% xlabel('Dx(m/s^2)')
% ylabel('F(N)')
% title('for mu=0.3')
% legend;


%% A) Brake Proportioning

% %intersection point
Fxfi=mu1*(wfs+mu1*W*h/L);
Fxri=mu1*(wrs-mu1*W*h/L);
% Fxfi=mu2*(wfs+mu2*W*h/L);
% Fxri=mu2*(wrs-mu2*W*h/L);

%xmf&r lines
B_r=mu1*wrs/(1+mu1*h/L);
B_f=mu1*wfs/(1-mu1*h/L);
% B_r=mu2*wrs/(1+mu2*h/L);
% B_f=mu2*wfs/(1-mu2*h/L);

slope_Fxmr = -mu1*h/L/(1+mu1*h/L);
slope_Fxmf = mu1*h/L/(1-mu1*h/L);
% slope_Fxmr = -mu2*h/L/(1+mu2*h/L);
% slope_Fxmf = mu2*h/L/(1-mu2*h/L);

x=0:0.1:Fxri;
x2=Fxri:0.1:(mu1*wrs/(1+mu1*h/L));
y1=slope_Fxmf*x+B_f;
y2=(1/slope_Fxmr)*x2-B_r*(1/slope_Fxmr);
% x2=Fxri:0.1:(mu2*wrs/(1+mu2*h/L));
% y1=slope_Fxmf*x+B_f;
% y2=(1/slope_Fxmr)*x2-B_r*(1/slope_Fxmr);


%% for standard of ece R13
D=round(g*(0.1+0.7*(mu1-0.2))/0.001)*0.001;% relation according to ece r13
% D=round(g*(0.1+0.7*(mu2-0.2))/0.001)*0.001;% relation according to ece r13

[~, index_D] = min(abs(Dx - D));
F1f = Fxmf(index_D);
F2r = Fxmr(index_D);
F1r=D*M-F1f;
F2f=D*M-F2r;
x3=F1r:0.1:F2r;
slop_standard=(F2f-F1f)/(F2r-F1r);
y_standard=slop_standard*x3+(F2f-F2r*slop_standard);

%% Braking Performance
slope_system=Fxfi/Fxri;
y3=slope_system*x;
proportion=1/slope_system

%% Plot
figure;
axis equal;
hold on;
plot(x,y1,'k','DisplayName', 'Front Lockup')
plot(x2,y2,'g','DisplayName', 'Rear Lockup')
plot(x3,y_standard,'r','DisplayName', 'ECER13 Standard, Dx='+string(D))
plot(x,y3,'b','DisplayName', 'Proportioning Line')
ylim([0, max(y1)*1.5]);
xlim([0, max(x2)*1.5]);
xlabel('Rear Brake Force(N)')
ylabel('Front Brake Force(N)')
title('for '+string(n)+' passenger and mu='+string(mu1))
% title('for '+string(n)+' passenger and mu='+string(mu2))
legend;
