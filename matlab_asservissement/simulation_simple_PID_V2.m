%% Pendule a roue de reaction - PID PUR, PID CASCADE et LQR - VERSION V2 : roue cylindrique (608 g, moto 2,40 kg)
% UN SEUL fichier .m (celui-ci) + DEUX modeles crees par le script :
%   pendule_pid_pur_V2.slx (PID pur) et pendule_pid_cascade_V2.slx (PID cascade)
% But : montrer qu'un PID sur l'angle seul ne ramene pas la roue au repos, que le PID
% cascade (boucle externe PI sur la vitesse de roue) corrige ce defaut, et comparer le
% PID cascade au LQR.
% Lancer avec Run : le modele est (re)cree, puis les essais sont simules :
%   1) depart a +10 / -10 deg                  : theta -> 0 mais la roue continue de tourner
%   2) perturbation : 3 poussees de 0,3 N.m pendant 0,1 s (t = 1, 4, 7 s) : la roue du PID s'emballe, la moto tombe ;
%      le meme essai est refait avec le LQR et les deux sont traces sur la meme figure
%   3) analyse lineaire sur une grille de gains : aucun jeu de gains ne stabilise tous les etats
%   4) PID cascade vs PID simple (depart a 10 deg et memes poussees)   -> PID_cascade_vs_simple_V2.png
%   5) PID cascade vs LQR (memes poussees)                             -> PID_cascade_vs_LQR_V2.png
% Schema du modele (aussi simple que celui du LQR, meme bloc State-Space) :
%   consigne -> e = theta - consigne -> PID (sature +/-12 V) -> Mux(u, p) -> Moto (State-Space)
%   p = couple de perturbation sur le chassis (bloc Perturbation, 0 par defaut)
%   Moto : x' = A x + B u + Bp p, y = x = [theta ; theta' ; w]   (w = vitesse relative de la roue)
%   Demux : theta revient sur l'erreur (PID pur sur l'angle) ; les 3 etats et u vont au Scope.
% A et B sont exactement ceux du script du LQR (modele linearise du rapport, equation (15)).
clear; close all; clc
ici = fileparts(mfilename('fullpath')); if isempty(ici), ici = pwd; end
cd(ici);
% resultats d'un ancien lancement effaces : les figures et le .slx viennent forcement de ce lancement
bdclose('all');
for f = {'PID_essai_10deg_V2.png','PID_essai_perturbation_V2.png','PID_cascade_vs_simple_V2.png','PID_cascade_vs_LQR_V2.png','pendule_pid_pur_V2.slx','pendule_pid_cascade_V2.slx'}
    if exist(fullfile(ici,f{1}),'file'), delete(fullfile(ici,f{1})); end
end

%% Donnees mecaniques (CAO SolidWorks, roue cylindrique de 0,608 kg)
Mg   = 2.40*0.10148*9.81;         % m_p*l_cm*g = k_g [N.m/rad]
J_p  = 0.03820593 - 0.00500505521; % J_O - J_2 = J_c + m_w l_2^2 [kg.m^2] (moto entiere, roue cylindrique)
J_2  = 0.00500505521;           % inertie de la roue cylindrique (centre de gravite, axe de rotation) [kg.m^2]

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

%% Choix des gains du PID  V_m = Kp e + Ki int(e) + Kd de/dt   (e = theta - theta_c)
% Boucle fermee (modele lineaire, filtre de derivee neglige) : en eliminant w, on obtient
%   s * [ a3 s^3 + a2 s^2 + a1 s + a0 ] = 0   avec
%   a3 = J_p J_2
%   a2 = b_e (J_p + J_2) + J_2 k_u Kd
%   a1 = J_2 (k_u Kp - Mg)
%   a0 = J_2 k_u Ki - Mg b_e
% Le facteur s donne TOUJOURS un pole nul : la vitesse de roue n'est pas regulee.
% Le reste est stable (critere de Routh) si a1 > 0, a0 > 0 et a2 a1 > a3 a0, soit :
%   1) Kp > Kp_min = Mg/k_u                 (le moteur doit battre la gravite)
%   2) Ki > Ki_min = Mg b_e/(J_2 k_u)       (l'integrale compense le frottement visqueux du moteur)
%   3) Ki < Ki_max = (a2 a1/a3 + Mg b_e)/(J_2 k_u)   (trop d'integrale fait osciller)
% Demarche : Kp = environ 3 Kp_min (marge et rapidite), Kd petit pour amortir sans
% amplifier le bruit, puis Ki dans [Ki_min ; Ki_max], plutot cote bas.
Kp = 80;   Ki = 400;   Kd = 3;   N = 100;   % N = filtre de la derivee
ku_ = Kt/Ra; be_ = Kt*Kb/Ra;
Kp_min = Mg/ku_;
Ki_min = Mg*be_/(J_2*ku_);
a3 = J_p*J_2; a2 = be_*(J_p+J_2) + J_2*ku_*Kd; a1 = J_2*(ku_*Kp - Mg);
Ki_max = (a2*a1/a3 + Mg*be_)/(J_2*ku_);
fprintf('Choix des gains : Kp_min = %.1f V/rad ; Ki_min = %.0f V/(rad.s) ; Ki_max = %.0f V/(rad.s) (pour Kp = %g, Kd = %g)\n', Kp_min, Ki_min, Ki_max, Kp, Kd);
assert(Kp > Kp_min && Ki > Ki_min && Ki < Ki_max, 'Gains PID hors de la zone stable : revoir Kp, Ki, Kd.');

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
m = 'pendule_pid_pur_V2';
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
exportgraphics(gcf,'PID_essai_10deg_V2.png','Resolution',200);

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
Ts = 1.5e-3;  Kr = [182.19 27.515 0.6850];       % u = Kr*x  (gain LQR de simulation_roue_reaction_V2.m, roue cylindrique)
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
exportgraphics(gcf,'PID_essai_perturbation_V2.png','Resolution',200);
if isempty(ichute)
    fprintf('Poussees de %.1f N.m : pas de chute en 10 s (|w| = %.1f rad/s)\n', pert_Nm, abs(w(end)));
else
    fprintf('Poussees de %.1f N.m : chute (|theta| > %.1f deg) a t = %.1f s ; vitesse de roue = %.1f rad/s (w_nl = %.1f)\n', ...
        pert_Nm, theta_chute, t(end), abs(w(end)), 330*2*pi/60);
end

%% ===================== PID CASCADE =====================
% Structure (meme principe que les codes du groupe et que l'article de Zaborniak et al., 2024) :
%   boucle EXTERNE  (PI sur la vitesse de roue)  : theta_ref = -(Kpw w + Kiw int(w)), sature a +/-8 deg
%   boucle INTERNE  (PID sur l'angle, MEMES gains que le PID simple) : u = Kp e + Ki int(e) + Kd de/dt,
%                                                                       e = theta - theta_ref, sature a +/-12 V
% Idee : pour freiner la roue, la moto doit pencher un peu du bon cote ; la gravite fournit alors
% le couple qui ramene w a 0. Le pole nul du PID simple disparait.
% Signe : en regime etabli tau = Mg theta, donc dw/dt = Mg theta / J_2 : pour faire baisser w > 0
% il faut theta < 0, d'ou le signe moins dans theta_ref.
% Choix des gains : boucle externe 3 a 4 fois plus lente que la boucle interne (verifie par les poles
% ci-dessous), Kpw fixe la vitesse de retour de la roue, Kiw (petit) annule l'ecart statique de w
% si le centre de gravite est decale.
Kpw = 0.003;    % [rad/(rad/s)]
Kiw = 0.001;    % [rad/rad]
th_ref_max = deg2rad(8);
% Poles en boucle fermee (modele lineaire, sans saturation) :
% etats : theta, theta', w, int(e), filtre de derivee, int(w)
Ce = [1 0 Kpw 0 0 Kiw];                         % e = theta - theta_ref = theta + Kpw w + Kiw int(w)
Acas = zeros(6); Acas(1:3,1:3) = A; Acas(4,:) = Ce; Acas(5,:) = N*Ce; Acas(5,5) = -N; Acas(6,3) = 1;
Kcas = (Kp+Kd*N)*Ce; Kcas(4) = Kcas(4) + Ki; Kcas(5) = Kcas(5) - Kd*N;
p_cas = eig(Acas + [B;0;0;0]*Kcas);
fprintf('\nPID cascade : Kp = %g ; Ki = %g ; Kd = %g (boucle interne) ; Kpw = %g ; Kiw = %g ; theta_ref sature a %g deg\n', ...
    Kp, Ki, Kd, Kpw, Kiw, rad2deg(th_ref_max));
if Kiw == 0, p_cas(abs(p_cas) < 1e-9) = []; end       % sans Kiw, l'etat int(w) n'est pas utilise (pole 0 fictif)
fprintf('  poles en boucle fermee : %s\n', mat2str(sort(p_cas).',3));
assert(all(real(p_cas) < 0), 'PID cascade instable : revoir Kpw, Kiw.');

%% Modele Simulink du PID CASCADE : pendule_pid_cascade_V2.slx
% Meme moto, meme PID interne, meme perturbation que pendule_pid_pur_V2.slx. Difference :
% la consigne d'angle n'est plus la constante 0 mais theta_ref, calcule par la boucle externe :
%   w (sortie 3 du Demux) -> PI_roue (Kpw, Kiw, sortie saturee +/-8 deg) -> Gain -1 -> theta_ref
mc = 'pendule_pid_cascade_V2';
ess_nom = {sprintf('depart a %d deg',theta0_deg), sprintf('3 poussees de %.1f N.m',pert_Nm)};
if bdIsLoaded(mc), close_system(mc,0); end
new_system(mc); open_system(mc);
set_param(mc,'Solver','ode45','StopTime','10','MaxStep','1e-3');
blc = @(src,nom,pos,varargin) add_block(src,[mc '/' nom],'Position',pos,varargin{:});
blc([S 'Math Operations/Sum'],'Erreur',[120 250 150 280],'Inputs','-+','IconShape','round');
blc([S 'Continuous/PID Controller'],'PID',[200 240 280 290],'P',v(Kp),'I',v(Ki),'D',v(Kd), ...
    'N',v(N),'LimitOutput','on','UpperSaturationLimit',v(MAX_V),'LowerSaturationLimit',v(-MAX_V), ...
    'AntiWindupMode','clamping');
blc([S 'Sources/Pulse Generator'],'Perturbation',[230 330 290 360],'PulseType','Time based', ...
    'Amplitude','0','Period','3','PulseWidth',v(100*0.1/3),'PhaseDelay','1');
blc([S 'Signal Routing/Mux'],'Entrees',[320 240 325 340],'Inputs','2');
blc([S 'Continuous/State-Space'],'Moto',[380 220 560 310],'A',mat2str(A,10),'B',mat2str([B Bp],10), ...
    'C','eye(3)','D','zeros(3,2)','X0',mat2str([deg2rad(theta0_deg);0;0],10));
blc([S 'Signal Routing/Demux'],'Demux',[640 200 645 320],'Outputs','3');
blc([S 'Continuous/PID Controller'],'PI_roue',[440 60 520 110],'Controller','PI','P',v(Kpw),'I',v(Kiw), ...
    'LimitOutput','on','UpperSaturationLimit',v(th_ref_max),'LowerSaturationLimit',v(-th_ref_max), ...
    'AntiWindupMode','clamping');
blc([S 'Math Operations/Gain'],'Signe',[300 70 340 100],'Gain','-1');
blc([S 'Sinks/Scope'],'Scope',[800 120 860 360],'NumInputPorts','5');
blc([S 'Sinks/To Workspace'],'Sauve_x',[640 380 720 405],'VariableName','simc_x','SaveFormat','Timeseries');
blc([S 'Sinks/To Workspace'],'Sauve_u',[640 430 720 455],'VariableName','simc_u','SaveFormat','Timeseries');
lc = @(a,b) add_line(mc,a,b,'autorouting','on');
lc('Erreur/1','PID/1'); lc('PID/1','Entrees/1'); lc('Perturbation/1','Entrees/2');
lc('Entrees/1','Moto/1'); lc('Moto/1','Demux/1');
lc('Demux/1','Erreur/2');                                     % boucle interne : l'angle
lc('Demux/3','PI_roue/1'); lc('PI_roue/1','Signe/1');         % boucle externe : la vitesse de roue
set_param(lc('Signe/1','Erreur/1'),'Name','theta_ref');
set_param(lc('PID/1','Scope/1'),'Name','motor_voltage');
set_param(lc('Demux/1','Scope/2'),'Name','pendulum_angle');
set_param(lc('Demux/2','Scope/3'),'Name','pendulum_velocity');
set_param(lc('Demux/3','Scope/4'),'Name','motor_velocity');
lc('Signe/1','Scope/5');
lc('Moto/1','Sauve_x/1'); lc('PID/1','Sauve_u/1');
save_system(mc, fullfile(ici,[mc '.slx']));
% Les deux essais dans Simulink (depart a 10 deg, puis 3 poussees) : resultats dans la console
for is = 1:2
  if is == 1
    set_param([mc '/Perturbation'],'Amplitude','0'); set_param([mc '/Moto'],'X0',mat2str([deg2rad(theta0_deg);0;0],10));
  else
    set_param([mc '/Perturbation'],'Amplitude',v(pert_Nm)); set_param([mc '/Moto'],'X0','[0;0;0]');
  end
  outc = sim(mc); tc = outc.simc_x.Time; Xc = squeeze(outc.simc_x.Data); Vc = squeeze(outc.simc_u.Data);
  if size(Xc,1) ~= numel(tc), Xc = Xc.'; end
  fprintf('Simulink PID cascade, %s : |theta| max = %.2f deg ; w a 10 s = %+.2f rad/s ; |w| max = %.1f rad/s ; |u| max = %.1f V\n', ...
      sprintf('%s', ess_nom{is}), max(abs(rad2deg(Xc(:,1)))), Xc(end,3), max(abs(Xc(:,3))), max(abs(Vc)));
end
set_param([mc '/Perturbation'],'Amplitude','0'); set_param([mc '/Moto'],'X0',mat2str([deg2rad(theta0_deg);0;0],10));
save_system(mc);

%% Simulation commune : PID simple et PID cascade dans la MEME boucle discrete que le LQR
% (bloqueur d'ordre zero, Ts = 1,5 ms, saturation +/-12 V, anti-emballement de l'integrale,
%  derivee filtree), sur la MEME moto (A, B, Bp). Seule difference : la boucle externe.
% Scenarios : 'dep' = depart a theta0_deg sans poussee ; 'pert' = depart a 0 deg et 3 poussees.
tC = (0:Ts:10)'; nC = numel(tC);
nomC = {'PID simple','PID cascade'}; scen = {'dep','pert'};
R = struct();
for ic = 1:2
  for is = 1:2
    xC = zeros(3,nC); uC = zeros(nC,1); rC = zeros(nC,1);
    if is == 1, xC(:,1) = [deg2rad(theta0_deg);0;0]; Pk = 0; else, Pk = pert_Nm; end
    Ie = 0; Iw = 0; Df = 0; e_prec = xC(1,1); kfin = nC;
    for k = 1:nC-1
      w_k = xC(3,k);
      if ic == 2                                   % boucle externe PI sur la vitesse de roue
        Iw = Iw + Ts*w_k;
        r = -(Kpw*w_k + Kiw*Iw);
        rs = max(-th_ref_max, min(th_ref_max, r));
        if r ~= rs, Iw = Iw - Ts*w_k; end          % anti-emballement
      else
        rs = 0;                                    % PID simple : consigne fixe theta = 0
      end
      e = xC(1,k) - rs;
      Df = (Df + N*(e - e_prec))/(1 + N*Ts); e_prec = e;   % derivee filtree N/(1+N/s)
      Ie = Ie + Ts*e;
      vC = Kp*e + Ki*Ie + Kd*Df; us = max(-MAX_V, min(MAX_V, vC));
      if vC ~= us, Ie = Ie - Ts*e; end             % anti-emballement
      uC(k) = us; rC(k) = rs;
      pk = Pk*any(tC(k) >= [1 4 7] & tC(k) < [1 4 7] + 0.1);
      xC(:,k+1) = Ad*xC(:,k) + Bd*us + Bpd*pk;
      if abs(rad2deg(xC(1,k+1))) > theta_chute, kfin = k+1; break; end   % moto au sol
    end
    uC(kfin) = uC(max(kfin-1,1)); rC(kfin) = rC(max(kfin-1,1));
    R(ic,is).t = tC(1:kfin); R(ic,is).th = rad2deg(xC(1,1:kfin))'; R(ic,is).w = xC(3,1:kfin)';
    R(ic,is).u = uC(1:kfin); R(ic,is).ref = rad2deg(rC(1:kfin)); R(ic,is).chute = kfin < nC;
    if is == 1
      fprintf('%-11s depart %d deg : |theta| max = %.2f deg ; w a 10 s = %+.2f rad/s ; |w| max = %.1f rad/s ; |u| max = %.1f V\n', ...
          nomC{ic}, theta0_deg, max(abs(R(ic,is).th)), R(ic,is).w(end), max(abs(R(ic,is).w)), max(abs(R(ic,is).u)));
    elseif R(ic,is).chute
      fprintf('%-11s poussees %.1f N.m : chute a t = %.2f s\n', nomC{ic}, pert_Nm, R(ic,is).t(end));
    else
      fprintf('%-11s poussees %.1f N.m : |theta| max = %.2f deg ; |w| max = %.1f rad/s ; w a 10 s = %+.2f rad/s ; |u| max = %.1f V\n', ...
          nomC{ic}, pert_Nm, max(abs(R(ic,is).th)), max(abs(R(ic,is).w)), R(ic,is).w(end), max(abs(R(ic,is).u)));
    end
  end
end
% coherence : la boucle discrete du PID simple redonne le resultat de Simulink (essai 2)
if isempty(ichute) && ~R(1,2).chute
  fprintf('Controle : w a 10 s, PID simple Simulink = %.1f rad/s ; boucle discrete = %.1f rad/s\n', w(end), R(1,2).w(end));
end
assert(abs(R(2,1).w(end)) < 0.05*max(abs(R(2,1).w)), 'Le PID cascade ne ramene pas la roue au repos.');

%% Figure 3 : PID cascade vs PID simple
coul = [0.85 0.33 0.10; 0.00 0.45 0.74];          % orange = PID simple, bleu = PID cascade
cLQR = [0.47 0.67 0.19];                          % vert = LQR
figure('Color','w','Position',[60 60 1200 650]); tl3 = tiledlayout(2,2,'TileSpacing','compact');
titres = {sprintf('Depart a %d deg',theta0_deg), sprintf('3 poussees de %.1f N.m (t = 1, 4, 7 s)',pert_Nm)};
for is = 1:2
  nexttile(is); hold on; grid on;
  for ic = 1:2, plot(R(ic,is).t, R(ic,is).th, 'Color', coul(ic,:), 'LineWidth', 1.4); end
  plot(R(2,is).t, R(2,is).ref, '--', 'Color', coul(2,:));
  ylabel('\theta (deg)'); title(titres{is}); xlim([0 10]);
  if is == 2, xline([1 4 7],':'); end
  legend({'PID simple','PID cascade','\theta_{ref} (cascade)'},'Location','best');
  nexttile(is+2); hold on; grid on;
  for ic = 1:2, plot(R(ic,is).t, R(ic,is).w, 'Color', coul(ic,:), 'LineWidth', 1.4); end
  yline(330*2*pi/60,'k--'); yline(-330*2*pi/60,'k--');
  ylabel('w (rad/s)'); xlabel('t (s)'); xlim([0 10]);
  if is == 2, xline([1 4 7],':'); end
end
title(tl3,'PID cascade vs PID simple : la boucle externe ramene la roue au repos');
exportgraphics(gcf,'PID_cascade_vs_simple_V2.png','Resolution',200);

%% Figure 4 : PID cascade vs LQR (memes poussees, meme moto, meme Ts)
figure('Color','w','Position',[80 80 1000 700]); tl4 = tiledlayout(3,1,'TileSpacing','compact');
nexttile; hold on; grid on;
plot(tL,thL,'Color',cLQR,'LineWidth',1.4); plot(R(2,2).t,R(2,2).th,'Color',coul(2,:),'LineWidth',1.4);
ylabel('\theta (deg)'); xline([1 4 7],':'); xlim([0 10]); legend({'LQR','PID cascade'},'Location','best');
nexttile; hold on; grid on;
plot(tL,wL,'Color',cLQR,'LineWidth',1.4); plot(R(2,2).t,R(2,2).w,'Color',coul(2,:),'LineWidth',1.4);
ylabel('w (rad/s)'); xline([1 4 7],':'); xlim([0 10]);
nexttile; hold on; grid on;
plot(tL,uL,'Color',cLQR,'LineWidth',1.4); plot(R(2,2).t,R(2,2).u,'Color',coul(2,:),'LineWidth',1.4);
ylabel('u (V)'); xlabel('t (s)'); xline([1 4 7],':'); xlim([0 10]);
title(tl4,sprintf('PID cascade vs LQR : 3 poussees de %.1f N.m (t = 1, 4, 7 s)', pert_Nm));
exportgraphics(gcf,'PID_cascade_vs_LQR_V2.png','Resolution',200);
fprintf('Bilan poussees %.1f N.m : |theta| max LQR = %.2f deg / cascade = %.2f deg ; |w| max LQR = %.1f / cascade = %.1f rad/s ; |u| max LQR = %.1f / cascade = %.1f V\n', ...
    pert_Nm, max(abs(thL)), max(abs(R(2,2).th)), max(abs(wL)), max(abs(R(2,2).w)), max(abs(uL)), max(abs(R(2,2).u)));

set_param([m '/Perturbation'],'Amplitude','0'); set_param(m,'StopTime','8');
set_param([m '/Moto'],'X0',mat2str([deg2rad(theta0_deg);0;0],10)); save_system(m);
open_system(m); open_system(mc);