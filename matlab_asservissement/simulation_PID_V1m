%% Pendule a roue de reaction - PID PUR sur l'angle - Simulink simple
% UN SEUL fichier .m (celui-ci) + UN SEUL modele : pendule_pid_simple.slx
% But : montrer qu'un PID sur l'angle seul est difficile a regler et insuffisant.
% Lancer avec Run : le modele est (re)cree, puis 3 essais sont simules :
%   1) depart a +10 / -10 deg                  : theta -> 0 mais la roue continue de tourner
%   2) perturbation : 3 poussees de 0,3 N.m pendant 0,1 s (t = 1, 4, 7 s) : la roue du PID s'emballe, la moto tombe ;
%      le meme essai est refait avec le LQR et les deux sont traces sur la meme figure
%   3) analyse lineaire sur une grille de gains : aucun jeu de gains ne stabilise tous les etats
% Schema du modele (aussi simple que celui du LQR, meme bloc State-Space) :
%   consigne -> e = theta - consigne -> PID (sature +/-12 V) -> Mux(u, p) -> Moto (State-Space)
%   p = couple de perturbation sur le chassis (bloc Perturbation, 0 par defaut)
%   Moto : x' = A x + B u + Bp p, y = x = [theta ; theta' ; w]   (w = vitesse relative de la roue)
%   Demux : theta revient sur l'erreur (PID pur sur l'angle) ; les 3 etats et u vont au Scope.
% A et B sont exactement ceux du script du LQR (modele linearise du rapport, equation (15)).
clear; close all; clc
ici = fileparts(mfilename('fullpath')); if isempty(ici), ici = pwd; end
cd(ici);

%% Donnees mecaniques (CAO SolidWorks, version finale : roue de 0,705 kg)
Mg   = 3.00*0.10314*9.81;       % m_p*l_cm*g = k_g [N.m/rad]
J_p  = 0.045491 - 0.004737921;      % J_O - J_2 = J_c + m_w l_2^2 [kg.m^2]
J_2  = 0.004737921;             % inertie axiale de la roue [kg.m^2]

%% Moteur Pololu 37D 30:1 avec encodeur, 12 V (fiche du FabLab : 330 tr/min, 14 kg.cm, 5,5 A)
MAX_V = 12;                     % tension d'alimentation [V]
Ra = 12/5.5;                    % resistance [ohm]            (12 V / 5,5 A au blocage)
tau_s = 14*0.0980665;           % couple de calage [N.m]
Kt = tau_s/5.5;                 % constante de couple [N.m/A]
Kb = 12/(330*2*pi/60);          % constante de FCEM [V.s/rad]
% (l'inductance La ~ 1 mH est negligee : La/Ra ~ 0,5 ms, bien plus rapide que le roulis)

%% Seuil de chute (au lieu d'une valeur arbitraire de 45 deg) :
% au-dela de theta_chute, le couple de gravite Mg*sin(theta) depasse le couple de calage
% tau_s du moteur : la moto ne peut plus etre redressee.
theta_chute = rad2deg(asin(min(1, tau_s/Mg)));   % [deg]

%% Gains du PID  V_m = Kp e + Ki int(e) + Kd de/dt   (e = theta - theta_c)
Kp = 80;   Ki = 400;   Kd = 3;   N = 100;   % N = filtre de la derivee

%% Essais
theta0_deg = 10;                % angle initial (le second essai utilise -10)
pert_Nm    = 0.3;               % poussee sur la moto : couple de 0,3 N.m pendant 0,1 s (essai 2)

fprintf('PID pur - Pololu 37D 30:1 sous %d V\n', MAX_V);
fprintf('Mg = %.4f N.m/rad ; J_p = %.4e ; J_2 = %.4e kg.m^2 ; Ra = %.3f ohm ; Kt = %.4f ; Kb = %.4f\n', Mg, J_p, J_2, Ra, Kt, Kb);
fprintf('Seuil de chute : asin(tau_s/Mg) = %.1f deg\n', theta_chute);
fprintf('PID : Kp = %.2f ; Ki = %.2f ; Kd = %.2f ; N = %d\n', Kp, Ki, Kd, N);

%% Analyse lineaire : y a-t-il des gains qui stabilisent TOUS les etats ?
ku = Kt/Ra; be = Kt*Kb/Ra;
A = [0 1 0; Mg/J_p 0 be/J_p; -Mg/J_p 0 -be*(1/J_2+1/J_p)];
B = [0; -ku/J_p; ku*(1/J_2+1/J_p)];
n_tot = 0; n_theta = 0; n_strict = 0;
for kp = [10 20 40 80 150 300 600 1200 2500]
  for ki = [0 5 20 100 400 1000]
    for kd = [0 0.5 1 3 10 30 100]
      Ac = [A zeros(3,2); 1 0 0 0 0; N 0 0 0 -N];       % etats : theta, theta', w, int(e), filtre D
      Kc = [kp+kd*N 0 0 ki -kd*N];
      ev = eig(Ac + [B;0;0]*Kc);
      n_tot = n_tot + 1;
      nz = ev(abs(ev) > 1e-6);                          % valeurs propres non nulles
      if all(real(ev) < -1e-6), n_strict = n_strict + 1; end
      if all(real(nz) < -0.5) && sum(abs(ev) <= 1e-6) == 1, n_theta = n_theta + 1; end
    end
  end
end
fprintf('\nAnalyse lineaire (%d jeux de gains testes) :\n', n_tot);
fprintf('  - jeux dont TOUS les poles sont strictement stables : %d\n', n_strict);
fprintf('  - jeux qui stabilisent theta mais laissent un pole a 0 (vitesse de roue non regulee) : %d (%.0f %%)\n', n_theta, 100*n_theta/n_tot);

%% Modele Simulink SIMPLE (valeurs numeriques ecrites dans les blocs : le .slx s'ouvre seul)
v = @(x) sprintf('%.10g', x);
m = 'pendule_pid_simple';
if bdIsLoaded(m), close_system(m,0); end
new_system(m); open_system(m);
set_param(m,'Solver','ode45','StopTime','8','MaxStep','1e-3');
blk = @(src,nom,pos,varargin) add_block(src,[m '/' nom],'Position',pos,varargin{:});
S = 'simulink/';
blk([S 'Sources/Constant'],'Consigne',[20 180 70 210],'Value','0');
blk([S 'Math Operations/Sum'],'Erreur',[120 250 150 280],'Inputs','-+','IconShape','round');
blk([S 'Continuous/PID Controller'],'PID',[200 240 280 290],'P',v(Kp),'I',v(Ki),'D',v(Kd), ...
    'N',v(N),'LimitOutput','on','UpperSaturationLimit',v(MAX_V),'LowerSaturationLimit',v(-MAX_V), ...
    'AntiWindupMode','clamping');
Bp = [0; 1/J_p; -1/J_p];        % entree de perturbation : couple sur le chassis
blk([S 'Sources/Pulse Generator'],'Perturbation',[230 330 290 360],'PulseType','Time based', ...
    'Amplitude','0','Period','3','PulseWidth',v(100*0.1/3),'PhaseDelay','1');   % poussees a t = 1, 4, 7 s
blk([S 'Signal Routing/Mux'],'Entrees',[320 240 325 340],'Inputs','2');
blk([S 'Continuous/State-Space'],'Moto',[380 220 560 310],'A',mat2str(A,10),'B',mat2str([B Bp],10), ...
    'C','eye(3)','D','zeros(3,2)','X0',mat2str([deg2rad(theta0_deg);0;0],10));
blk([S 'Signal Routing/Demux'],'Demux',[640 200 645 320],'Outputs','3');
blk([S 'Sinks/Scope'],'Scope',[800 120 860 340],'NumInputPorts','4');
blk([S 'Sinks/To Workspace'],'Sauve_x',[640 380 720 405],'VariableName','sim_x','SaveFormat','Timeseries');
blk([S 'Sinks/To Workspace'],'Sauve_u',[640 430 720 455],'VariableName','sim_u','SaveFormat','Timeseries');
lien = @(a,b) add_line(m,a,b,'autorouting','on');
lien('Consigne/1','Erreur/1');  lien('Erreur/1','PID/1');
lien('PID/1','Entrees/1');      lien('Perturbation/1','Entrees/2');  lien('Entrees/1','Moto/1');         lien('Moto/1','Demux/1');
lien('Demux/1','Erreur/2');                                   % retour : l'angle seul
set_param(lien('PID/1','Scope/1'),'Name','motor_voltage');
set_param(lien('Demux/1','Scope/2'),'Name','pendulum_angle');
set_param(lien('Demux/2','Scope/3'),'Name','pendulum_velocity');
set_param(lien('Demux/3','Scope/4'),'Name','motor_velocity');
lien('Moto/1','Sauve_x/1');     lien('PID/1','Sauve_u/1');
save_system(m, fullfile(ici,[m '.slx']));

%% Essai 1 : depart a +10 et -10 deg
figure('Color','w','Position',[60 60 1000 650]);
tl = tiledlayout(3,1,'TileSpacing','compact');
etiq = {'\theta (deg)','vitesse roue relative w (rad/s)','tension u (V)'};
for j = 1:3, ax(j) = nexttile; hold on; grid on; ylabel(etiq{j}); end %#ok<SAGROW>
set_param([m '/Perturbation'],'Amplitude','0'); set_param(m,'StopTime','8');
for ang = [theta0_deg, -theta0_deg]
    set_param([m '/Moto'],'X0',mat2str([deg2rad(ang);0;0],10));
    out = sim(m); t = out.sim_x.Time; X = squeeze(out.sim_x.Data); V = squeeze(out.sim_u.Data);
    if size(X,1) ~= numel(t), X = X.'; end
    th = rad2deg(X(:,1)); w = X(:,3);
    plot(ax(1),t,th); plot(ax(2),t,w); plot(ax(3),t,V);
    fprintf('Depart %+3d deg : theta a 8 s = %+.2f deg ; |theta| max = %.1f deg ; w a 8 s = %+.1f rad/s ; |u| max = %.1f V\n', ...
        ang, th(end), max(abs(th)), w(end), max(abs(V)));
end
legend(ax(1),{sprintf('%+d deg',theta0_deg),sprintf('%+d deg',-theta0_deg)});
xlabel(ax(3),'t (s)'); title(tl,'PID pur sur l''angle : theta -> 0 mais la roue ne revient pas au repos');
exportgraphics(gcf,'PID_essai_10deg.png','Resolution',200);

%% Essai 2 : perturbation (poussees sur la moto), depart a 0 deg
set_param([m '/Perturbation'],'Amplitude',v(pert_Nm));
set_param([m '/Moto'],'X0','[0;0;0]'); set_param(m,'StopTime','10');
out = sim(m); t = out.sim_x.Time; X = squeeze(out.sim_x.Data);
if size(X,1) ~= numel(t), X = X.'; end
th = rad2deg(X(:,1)); w = X(:,3);
ichute = find(abs(th) > theta_chute, 1);
if ~isempty(ichute), t = t(1:ichute); th = th(1:ichute); w = w(1:ichute); end   % moto au sol : on arrete les courbes
% --- Meme essai avec le LQR, pour comparer sur la meme figure ---
% Le LQR (gain Kr de simulation_roue_reaction.m, regle de Bryson, Ts = 1,5 ms) est simule ici
% directement en boucle discrete sur la MEME moto (memes A, B, Bp) : bloqueur d'ordre zero sur u,
% saturation +/-12 V, memes poussees. Pas besoin de Simulink ni de la Control System Toolbox.
Ts = 1.5e-3;  Kr = [158.27 16.013 0.7637];       % u = Kr*x  (valeurs du rapport, section 4.2)
Bp = [0; 1/J_p; -1/J_p];
Md = expm([A B Bp; zeros(2,5)]*Ts);              % discretisation exacte (bloqueur d'ordre zero)
Ad = Md(1:3,1:3); Bd = Md(1:3,4); Bpd = Md(1:3,5);
tL = (0:Ts:10)'; xL = zeros(3,numel(tL)); uL = zeros(numel(tL),1);
for k = 1:numel(tL)-1
    p = pert_Nm*any(tL(k) >= [1 4 7] & tL(k) < [1 4 7] + 0.1);   % poussee de 0,1 s a t = 1, 4, 7 s
    uL(k) = max(-MAX_V, min(MAX_V, Kr*xL(:,k)));
    xL(:,k+1) = Ad*xL(:,k) + Bd*uL(k) + Bpd*p;
end
thL = rad2deg(xL(1,:)'); wL = xL(3,:)';
fprintf('LQR, memes poussees : |theta| max = %.2f deg ; |w| max = %.1f rad/s ; w a 10 s = %.2f rad/s ; |u| max = %.1f V\n', ...
    max(abs(thL)), max(abs(wL)), wL(end), max(abs(uL)));

% --- Figure : PID et LQR sur le meme graphique ---
figure('Color','w','Position',[80 80 1000 500]); tl2 = tiledlayout(2,1,'TileSpacing','compact');
nexttile; hold on; grid on;
plot(tL,thL,'LineWidth',1.4); plot(t,th,'LineWidth',1.4);
ylabel('\theta (deg)'); yline(theta_chute,'r--'); yline(-theta_chute,'r--'); xline([1 4 7],':'); xlim([0 10]);
legend({'LQR','PID'},'Location','northwest');
nexttile; hold on; grid on;
plot(tL,wL,'LineWidth',1.4); plot(t,w,'LineWidth',1.4);
ylabel('w (rad/s)'); xlabel('t (s)'); yline(330*2*pi/60,'k--'); yline(-330*2*pi/60,'k--'); xline([1 4 7],':'); xlim([0 10]);
title(tl2,sprintf('3 poussees de %.1f N.m (t = 1, 4, 7 s) : le LQR revient au repos, la roue du PID s''emballe', pert_Nm));
exportgraphics(gcf,'PID_essai_perturbation.png','Resolution',200);
if isempty(ichute)
    fprintf('Poussees de %.1f N.m : pas de chute en 10 s (|w| = %.1f rad/s)\n', pert_Nm, abs(w(end)));
else
    fprintf('Poussees de %.1f N.m : chute (|theta| > %.1f deg) a t = %.1f s ; vitesse de roue = %.1f rad/s (w_nl = %.1f)\n', ...
        pert_Nm, theta_chute, t(end), abs(w(end)), 330*2*pi/60);
end
set_param([m '/Perturbation'],'Amplitude','0'); set_param(m,'StopTime','8');
set_param([m '/Moto'],'X0',mat2str([deg2rad(theta0_deg);0;0],10)); save_system(m);
open_system(m);
