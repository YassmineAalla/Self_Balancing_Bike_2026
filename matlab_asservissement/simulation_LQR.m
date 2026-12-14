
%% =====================================================================
%%  Gr5 - Moto auto-equilibree a roue de reaction
%%  Dimensionnement des actionneurs + asservissement (LQR) + modele Simulink
%% =====================================================================
%  Contenu
%    1. Parametres mecaniques (CAO) et moteur de la roue de reaction
%    2. Modele linearise + LQR discret
%    3. Pre-dimensionnement analytique (profil triangulaire de theta_dot)
%    4. Validation par simulation non lineaire (+/-10 deg)
%    5. Masse de la roue de reaction, choix du motoreducteur
%    6. Robustesse (retard, erreur de modele, seuil, biais capteur)
%    7. PID vs LQR
%    8. Traction, freinage, direction, energie
%    9. Modele Simulink du LQR (meme structure que pendule_pid_simple.slx)
%  Les valeurs marquees [A CONFIRMER] sont des hypotheses a remplacer par
%  les valeurs lues sur la CAO SolidWorks.
%  Necessite : Control System Toolbox (dlqr) ; Simulink pour la section 9.
% ======================================================================
clear; close all; clc
try, pkg load control; catch, end            %#ok<*CTCH> (Octave seulement)
ici = fileparts(mfilename('fullpath')); if isempty(ici), ici = pwd; end
cd(ici);
do_plots       = true;     % false : calculs seuls (sans figures)
lancer_simulink = true;    % true : construit et simule pendule_lqr_simple.slx (section 9)

%% ======================================================================
%% 1. PARAMETRES MECANIQUES (CAO SolidWorks) ET MOTEUR
%% ======================================================================
P.g     = 9.81;
P.m_p   = 3.55;            % masse totale, roue de reaction incluse [kg]
P.l_cm  = 0.10;            % hauteur du centre de masse total [m]
P.J_O   = 0.054404153;     % inertie totale autour de l'axe de roulis au sol [kg.m^2]
P.mw0   = 0.70531;         % masse de la roue de reaction CAO [kg]
P.J20   = 0.004737921;     % inertie axiale de la roue CAO [kg.m^2]
P.l2    = 0.1461;          % hauteur de l'axe de la roue de reaction [m]
P.kappa = P.J20/P.mw0;     % J2 = kappa*m_w (roue homothetique a la CAO)
P.Jc    = P.J_O - P.J20 - P.mw0*P.l2^2;   % inertie du chassis seul (au pivot)
P.Sc    = P.m_p*P.l_cm - P.mw0*P.l2;      % moment statique du chassis seul
assert(P.J20 > 0 && P.Jc > 0, 'Inerties J_2 et J_c doivent etre positives.');
M_c = P.m_p - P.mw0;  h_c = P.Sc/M_c;
fprintf('=== Parametres CAO ===\n');
fprintf('J_c = %.4e kg.m^2, S_c = %.4e kg.m, M_c = %.4f kg, h_c = %.4f m\n', P.Jc, P.Sc, M_c, h_c);
fprintf('Roue CAO : m_w = %.5f kg, J_2 = %.4e kg.m^2, rayon de giration = %.4f m\n', P.mw0, P.J20, sqrt(P.kappa));

P.MAXU = 12;                    % tension maximale appliquee au moteur [V]
P.Ts   = 1.5e-3;                % periode d'echantillonnage [s]
P.fall_deg = 45;                % critere de chute [deg]
P.retard   = 0;                 % retard pur en nombre d'echantillons
P.biais    = 0;                 % biais de mesure de l'angle [rad]
P.k_service = 0.95;             % w_service = k_service * w_nl
T_rise  = 0.5;                  % temps de retour impose [s]
th_spec = 10;                   % inclinaison initiale du cahier des charges [deg]

% Catalogue : nom, couple de calage [N.m], vitesse a vide [tr/min], source
cat_m(1).nom='19:1';  cat_m(1).tau=8.5*0.0980665; cat_m(1).rpm=530; cat_m(1).src='fiche Pololu';
cat_m(2).nom='30:1';  cat_m(2).tau=14*0.0980665;  cat_m(2).rpm=330; cat_m(2).src='fiche Pololu';
cat_m(3).nom='50:1';  cat_m(3).tau=2.06;          cat_m(3).rpm=200; cat_m(3).src='presentation precedente (a verifier)';
cat_m(4).nom='100:1'; cat_m(4).tau=3.33;          cat_m(4).rpm=100; cat_m(4).src='presentation precedente (a verifier)';
i_roue = 2;                                    % moteur retenu pour la roue de reaction : 30:1
Pm = motor_model(P, cat_m(i_roue).tau, cat_m(i_roue).rpm);
Pm.w_service = P.k_service*Pm.wnl;
fprintf('\n=== Moteur roue de reaction %s ===\n', cat_m(i_roue).nom);
fprintf('k_u = %.5f N.m/V, b_e = %.5f N.m.s/rad, w_nl = %.2f rad/s, tau_s = %.4f N.m, w_service = %.2f rad/s\n', ...
    Pm.ku, Pm.be, Pm.wnl, Pm.tau_s, Pm.w_service);
% Parametres electriques equivalents (utilises par le modele Simulink)
Mot.Ra = 12/5.5;                       % [ohm] 12 V / 5.5 A (courant de calage, fiche)
Mot.Kt = Pm.tau_s/5.5;                 % [N.m/A]
Mot.Kb = 12/Pm.wnl;                    % [V.s/rad]
Mot.La = 1e-3;                         % [H] ESTIME : a mesurer au LCR-metre
fprintf('Ra = %.3f ohm, Kt = %.4f N.m/A, Kb = %.4f V.s/rad (k_u = Kt/Ra = %.4f, b_e = Kt*Kb/Ra = %.4f), L_a = %.1f mH (estime)\n', ...
    Mot.Ra, Mot.Kt, Mot.Kb, Mot.Kt/Mot.Ra, Mot.Kt*Mot.Kb/Mot.Ra, Mot.La*1e3);

%% ======================================================================
%% 2. MODELE LINEARISE ET LQR DISCRET
%% ======================================================================
[A,B,Jp,J2,kg] = plant(Pm.mw0,Pm);
Kr = lqr_gain(A,B,Pm,Pm.w_service);
pd = eig(expm((A+B*Kr)*Pm.Ts));
fprintf('\n=== Modele linearise ===\n');
fprintf('J_p = %.4e kg.m^2, J_2 = %.4e kg.m^2, k_g = %.4f N.m/rad, pole instable = %.2f rad/s\n', Jp, J2, kg, sqrt(kg/Jp));
fprintf('Kr = [%8.2f  %8.3f  %8.4f]  (V/rad, V/(rad/s), V/(rad/s)) ; |poles BF| max = %.4f\n', Kr, max(abs(pd)));
Md = expm([A B;zeros(1,4)]*Pm.Ts);
assert(rank(ctrb(Md(1:3,1:3), Md(1:3,4)))==3,'non commandable');
assert(all(abs(pd) < 1),'boucle fermee instable');

%% ======================================================================
%% 3. PRE-DIMENSIONNEMENT ANALYTIQUE (profil triangulaire de theta_dot)
%% ======================================================================
fprintf('\n=== Pre-dimensionnement analytique (theta0 = %d deg, T = %.1f s) ===\n', th_spec, T_rise);
S = presizing(Pm, deg2rad(th_spec), T_rise);
fprintf('tau_req = %.3f N.m (tau_s = %.3f) -> marge %+.1f %% | H(T/2) = %.4f, H_max exact = %.4f N.m.s | w_rel,pic = %.1f rad/s (w_service = %.1f)\n', ...
    S.tau_req, Pm.tau_s, 100*(Pm.tau_s-S.tau_req)/S.tau_req, S.H_T2, S.H_max, S.w_pic, Pm.w_service);
fprintf('J2,min(exact) = %.3e kg.m^2 (J2 = %.3e) -> marge %+.1f %% ; theta_max couple = %.1f deg ; theta_max vitesse = %.1f deg\n', ...
    S.J2min, J2, 100*(J2-S.J2min)/S.J2min, S.th_c, S.th_v);
fprintf('J2,min par moteur (H_max/w_service ; exact) :\n');
for k = 1:numel(cat_m)
    Pk = motor_model(P,cat_m(k).tau,cat_m(k).rpm); Pk.w_service = P.k_service*Pk.wnl;
    Sk = presizing(Pk, deg2rad(th_spec), T_rise);
    fprintf('  %-6s : w_service = %5.1f rad/s, H(T/2)/w_s = %.3e, exact = %.3e (marge %+.1f %%), tau_req = %.3f vs tau_s = %.3f\n', ...
        cat_m(k).nom, Pk.w_service, Sk.H_T2/Pk.w_service, Sk.J2min, 100*(Pk.kappa*Pk.mw0-Sk.J2min)/Sk.J2min, Sk.tau_req, Pk.tau_s);
end

%% ======================================================================
%% 4. SIMULATION NON LINEAIRE : LQR discret, +/- theta0
%% ======================================================================
fprintf('\n=== Simulation non lineaire (LQR discret, RK4, Ts = %.1f ms) ===\n', P.Ts*1e3);
am_v = angle_max(Pm.mw0,Pm,Pm.w_service,T_rise,false);
fprintf('theta0,max (simulation) = %.2f deg\n', am_v);
Rsave = cell(1,2);
for s = 1:2
    ang = th_spec*(3-2*s);
    R = simulate(Pm.mw0, ang, 5, Pm, Pm.w_service);
    Rsave{s} = R;
    fprintf('theta0 = %+3d deg : ok = %d, w_max = %.1f rad/s (%.0f %% w_nl), t(theta=0) = %.3f s, tau_max = %.3f N.m, tau_rms = %.3f N.m (%.0f %% tau_s)\n', ...
        ang, R.ok, R.wmax, 100*R.wmax/Pm.wnl, R.t_cross, R.taumax, R.taurms, 100*R.taurms/Pm.tau_s);
end
if do_plots
    couleurs = lines(2);
    figure('Color','w','Position',[60 60 1000 700]);
    tl = tiledlayout(4,1,'TileSpacing','compact');
    etiq = {'\theta (deg)','\theta'' (rad/s)','vitesse roue relative (rad/s)','tension (V)'};
    for j = 1:4, ax(j) = nexttile; hold on; grid on; ylabel(etiq{j}); end %#ok<SAGROW>
    for s = 1:2
        R = Rsave{s}; ang = th_spec*(3-2*s);
        plot(ax(1),R.t,rad2deg(R.x(:,1)),'-','Color',couleurs(s,:),'LineWidth',1.4,'DisplayName',sprintf('%+d deg (ok=%d)',ang,R.ok));
        plot(ax(2),R.t,R.x(:,2),'-','Color',couleurs(s,:),'LineWidth',1.4);
        plot(ax(3),R.t,R.x(:,3),'-','Color',couleurs(s,:),'LineWidth',1.4);
        stairs(ax(4),R.t(1:end-1),R.u,'-','Color',couleurs(s,:),'LineWidth',1.4);
    end
    yline(ax(3), Pm.wnl,'k--','w_{nl}'); yline(ax(3),-Pm.wnl,'k--');
    yline(ax(3), Pm.w_service,'k:','w_{service}'); yline(ax(3),-Pm.w_service,'k:');
    xlabel(ax(4),'t (s)'); legend(ax(1),'Location','best');
    title(tl,sprintf('LQR discret - moteur %s - \\theta_0 = \\pm%d deg', cat_m(i_roue).nom, th_spec));
    exportgraphics(gcf,'results_LQR.png','Resolution',200);
end

%% ======================================================================
%% 5. MASSE DE LA ROUE ET CHOIX DU MOTOREDUCTEUR
%% ======================================================================
fprintf('\n=== Intervalle de masse de la roue (J2 = kappa*m_w, geometrie homothetique CAO) ===\n');
m_vec = 0.50:0.25:2.50;
amv = zeros(size(m_vec)); amv_f = amv;
for b = 1:numel(m_vec)
    amv(b)   = angle_max(m_vec(b),Pm,Pm.w_service,T_rise,false);
    amv_f(b) = angle_max(m_vec(b),Pm,Pm.w_service,T_rise,true);
end
fprintf('%6s | %12s %14s\n','m_w','theta0,max','theta0,max<=0.5s');
for b = 1:numel(m_vec), fprintf('%6.2f | %12.2f %14.2f\n', m_vec(b), amv(b), amv_f(b)); end
[mi,ma] = intervalle(m_vec, amv, th_spec);
fprintf('theta0 = %d deg : m_w dans [%.2f ; %.2f] kg\n', th_spec, mi, ma);
R_anneau = 0.10; Pa = Pm; Pa.kappa = R_anneau^2;
fprintf('Variante anneau R = %.2f m (J2 = m R^2), m_w = 0.70 kg : theta0,max = %.2f deg\n', R_anneau, angle_max(0.70,Pa,Pa.w_service,T_rise,false));
if do_plots
    figure('Color','w','Position',[120 60 780 470]);
    th_grid = 4:0.25:14; C = zeros(numel(th_grid),numel(m_vec));
    for b = 1:numel(m_vec), C(:,b) = (th_grid(:) <= amv(b)) + (th_grid(:) <= amv_f(b)); end
    imagesc(m_vec, th_grid, C); set(gca,'YDir','normal'); hold on; caxis([0 2]);
    colormap([0.85 0.35 0.35; 0.98 0.75 0.30; 0.45 0.80 0.45]);
    plot(Pm.mw0, th_spec, 'ks','MarkerFaceColor','y','MarkerSize',14,'LineWidth',2);
    plot(m_vec, amv, 'k-','LineWidth',1.2);
    xlabel('Masse de la roue m_w [kg]'); ylabel('\theta_0 [deg]');
    title('rouge : echec | orange : stabilise > 0,5 s | vert : stabilise \leq 0,5 s');
    legend({'roue CAO','limite simulee'},'Location','southeast');
    exportgraphics(gcf,'carte_faisabilite.png','Resolution',200);
end
fprintf('\n=== Comparaison des motoreducteurs (roue CAO) ===\n');
fprintf('%-6s | %8s %8s | %12s\n','moteur','tau_s','w_nl','theta0,max');
for k = 1:numel(cat_m)
    Pk = motor_model(P,cat_m(k).tau,cat_m(k).rpm); Pk.w_service = P.k_service*Pk.wnl;
    fprintf('%-6s | %8.3f %8.2f | %12.2f\n', cat_m(k).nom, Pk.tau_s, Pk.wnl, angle_max(Pk.mw0,Pk,Pk.w_service,T_rise,false));
end

%% ======================================================================
%% 6. ROBUSTESSE (retard, erreur de modele, seuil de service, biais capteur)
%% ======================================================================
fprintf('\n=== Robustesse, theta0 = %d deg ===\n', th_spec);
for d = 0:4
    Q_ = Pm; Q_.retard = d;
    R = simulate(Q_.mw0, th_spec, 4, Q_, Q_.w_service);
    fprintf('retard = %d ech. (%.1f ms) : ok = %d, w_max = %.1f rad/s\n', d, d*Q_.Ts*1e3, R.ok, R.wmax);
end
for e = [-0.2 -0.1 0 0.1 0.2]
    R = simulate_mismatch(Pm, th_spec, 4, 1+e);
    fprintf('erreur de %+3.0f %% sur k_g et J_p reels : ok = %d, w_max = %.1f rad/s\n', 100*e, R.ok, R.wmax);
end
for ks = [0.90 0.95 1.00]
    fprintf('seuil de service %.2f w_nl : theta0,max = %.2f deg\n', ks, angle_max(Pm.mw0,Pm,ks*Pm.wnl,T_rise,false));
end
Q_ = Pm; Q_.biais = deg2rad(0.5);
Rb = simulate(Q_.mw0, 0, 60, Q_, Q_.w_service);
fprintf('Biais de mesure +0.5 deg, depart a 0 deg, 60 s (LQR) : chute = %d, w(60 s) = %.2f rad/s, theta reel = %.3f deg\n', ...
    Rb.fell, Rb.x(end,3), rad2deg(Rb.x(end,1)));

%% ======================================================================
%% 7. PID vs LQR (theta0 = 10 deg)
%% ======================================================================
pid = [80 400 3];                         % Kp [V/rad], Ki [V/rad.s], Kd [V.s/rad] (voir simulation_simple_PID.m)
Rl = simulate(Pm.mw0, th_spec, 5, Pm, Pm.w_service);
Rp = simulate(Pm.mw0, th_spec, 5, Pm, Pm.w_service, pid);
fprintf('\n=== PID vs LQR (theta0 = %d deg) ===\n', th_spec);
fprintf('Fin a 5 s - LQR : theta = %.2f deg, w = %.1f rad/s ; PID : theta = %.2f deg, w = %.1f rad/s (w_max = %.1f)\n', ...
    rad2deg(Rl.x(end,1)), Rl.x(end,3), rad2deg(Rp.x(end,1)), Rp.x(end,3), Rp.wmax);
Q_ = Pm; Q_.biais = deg2rad(0.5);
Rpb = simulate(Q_.mw0, 0, 20, Q_, Q_.w_service, pid);
fprintf('PID + biais capteur 0.5 deg : chute = %d a t = %.2f s\n', Rpb.fell, Rpb.t(end));
if do_plots
    figure('Color','w','Position',[140 80 900 700]); tiledlayout(3,1,'TileSpacing','compact');
    nexttile; hold on; grid on; plot(Rl.t,rad2deg(Rl.x(:,1)),'LineWidth',1.5); plot(Rp.t,rad2deg(Rp.x(:,1)),'LineWidth',1.5);
    ylabel('\theta (deg)'); legend('LQR','PID');
    nexttile; hold on; grid on; plot(Rl.t,Rl.x(:,3),'LineWidth',1.5); plot(Rp.t,Rp.x(:,3),'LineWidth',1.5); ylabel('w roue (rad/s)');
    nexttile; hold on; grid on; stairs(Rl.t(1:end-1),Rl.u,'LineWidth',1.5); stairs(Rp.t(1:end-1),Rp.u,'LineWidth',1.5);
    ylabel('tension (V)'); xlabel('t (s)');
    exportgraphics(gcf,'resultats_pid.png','Resolution',200);
end

%% ======================================================================
%% 8. TRACTION, FREINAGE, DIRECTION, ENERGIE
%% ======================================================================
T.Vn    = 12;
T.rpm   = 530;                  % fiche Pololu 19:1 : 530 tr/min a vide
T.wnl   = T.rpm*2*pi/60;        % 55.50 rad/s
T.tau_s = 8.5*0.0980665;        % 0.834 N.m
T.eta   = 0.90;                 % courroie + paliers (le rendement du reducteur est deja dans la fiche)
T.Rw    = 0.10;                 % rayon de la roue motrice [m]   [A CONFIRMER sur la CAO]
T.N     = 2.0;                  % reduction courroie (omega_moteur/omega_roue) [A CONFIRMER : poulies]
T.Cr    = 0.02;                 % resistance au roulement
T.acc   = 0.5;                  % acceleration souhaitee [m/s^2]
T.v     = 5/3.6;                % vitesse maximale [m/s]
T.alpha = atan(0.15);           % pente 15 %
T.M     = P.m_p;                % masse du vehicule
verifier_traction(T,P);
verifier_freinage(T,P);
verifier_direction(T,P);
verifier_energie(P);

%% ======================================================================
%% 9. MODELE SIMULINK DU LQR (meme structure que pendule_pid_simple.slx)
%% ======================================================================
Ts = P.Ts; MAXU = P.MAXU; x0 = [deg2rad(th_spec);0;0]; %#ok<NASGU>
save('parametres_simulink.mat','A','B','Kr','Ts','x0','MAXU','Mot');
fprintf('\nparametres_simulink.mat ecrit (A, B, Kr, Ts, x0, MAXU, Mot)\n');
if lancer_simulink
    try
        m = construire_simulink_lqr(Pm,Mot,Kr,th_spec,5);
        if do_plots
            figure('Color','w','Position',[160 100 1000 650]); tl = tiledlayout(3,1,'TileSpacing','compact');
            etiq = {'\theta (deg)','vitesse roue relative \phi'' (rad/s)','tension V_m (V)'};
            for j = 1:3, ax2(j) = nexttile; hold on; grid on; ylabel(etiq{j}); end %#ok<SAGROW>
        end
        for s = 1:2
            ang = th_spec*(3-2*s);
            set_param([m '/Int_theta'],'InitialCondition',sprintf('%.10g',deg2rad(ang)));
            out = sim(m);
            t = out.sim_theta.Time; th = rad2deg(out.sim_theta.Data); w = out.sim_phid.Data; V = out.sim_V.Data;
            fprintf('Simulink, depart %+3d deg : theta(5 s) = %+.3f deg ; |phi''|max = %.1f rad/s ; |V|max = %.1f V (script : %.1f rad/s)\n', ...
                ang, th(end), max(abs(w)), max(abs(V)), Rsave{s}.wmax);
            if do_plots
                plot(ax2(1),t,th); plot(ax2(2),t,w); plot(ax2(3),t,V);
                plot(ax2(1),Rsave{s}.t,rad2deg(Rsave{s}.x(:,1)),'k:');
                plot(ax2(2),Rsave{s}.t,Rsave{s}.x(:,3),'k:');
            end
        end
        if do_plots
            xlabel(ax2(3),'t (s)'); title(tl,'Simulink (continu, avec L_a) vs script (RK4, pointilles)');
            exportgraphics(gcf,'simulink_vs_script.png','Resolution',200);
        end
        set_param([m '/Int_theta'],'InitialCondition',sprintf('%.10g',deg2rad(th_spec))); save_system(m); open_system(m);
    catch err
        fprintf('Section Simulink ignoree (%s)\n', err.message);
    end
end

%% ======================================================================
%% FONCTIONS LOCALES
%% ======================================================================
function m = construire_simulink_lqr(Pm,Mot,Kr,theta0_deg,tfin)
    % Meme structure que pendule_pid_simple.slx : MCC (1/(La s+Ra), Kt, Kb) + OID
    % (theta'' = (Mg sin(theta) - tau)/J_p ; phi'' = tau/J_2 - theta''), mais le
    % PID est remplace par le retour d'etat echantillonne u = Kr*[theta; theta'; phi'].
    [~,~,Jp,J2,kg] = plant(Pm.mw0,Pm);
    v = @(x) sprintf('%.10g', x);
    m = 'pendule_lqr_simple';
    if bdIsLoaded(m), close_system(m,0); end
    new_system(m); open_system(m);
    set_param(m,'Solver','ode45','StopTime',num2str(tfin),'MaxStep','1e-3');
    blk = @(src,nom,pos,varargin) add_block(src,[m '/' nom],'Position',pos,varargin{:});
    S = 'simulink/';
    % --- correcteur LQR (retour d'etat echantillonne) ---
    blk([S 'Signal Routing/Mux'],'Etat_x',[20 230 25 310],'Inputs','3');
    blk([S 'Discrete/Zero-Order Hold'],'ZOH',[60 255 100 285],'SampleTime',v(Pm.Ts));
    blk([S 'Math Operations/Gain'],'Kr',[130 255 190 285],'Gain',mat2str(Kr,10),'Multiplication','Matrix(K*u)');
    blk([S 'Discontinuities/Saturation'],'Sat_V',[220 255 260 285],'UpperLimit',v(Pm.MAXU),'LowerLimit',v(-Pm.MAXU));
    % --- MCC (moteur a courant continu) ---
    blk([S 'Math Operations/Sum'],'Vm_moins_Eb',[340 90 370 120],'Inputs','+-','IconShape','round');
    blk([S 'Continuous/Transfer Fcn'],'Electrique',[410 85 490 125],'Numerator','1','Denominator',sprintf('[%s %s]',v(Mot.La),v(Mot.Ra)));
    blk([S 'Math Operations/Gain'],'Kt',[530 90 570 120],'Gain',v(Mot.Kt));
    blk([S 'Discontinuities/Saturation'],'Sat_tau',[590 90 620 120],'UpperLimit',v(Pm.tau_s),'LowerLimit',v(-Pm.tau_s));
    blk([S 'Math Operations/Gain'],'Kb',[400 230 480 260],'Gain',v(Mot.Kb),'Orientation','left');
    % --- OID (dynamique mecanique) ---
    blk([S 'Math Operations/Sum'],'Gravite_moins_tau',[650 90 680 120],'Inputs','+-','IconShape','round');
    blk([S 'Math Operations/Gain'],'Inv_Jp',[720 90 760 120],'Gain',v(1/Jp));
    blk([S 'Continuous/Integrator'],'Int_theta_point',[800 90 830 120]);
    blk([S 'Continuous/Integrator'],'Int_theta',[880 90 910 120],'InitialCondition',v(deg2rad(theta0_deg)));
    blk([S 'Math Operations/Trigonometric Function'],'Sinus',[860 10 900 40],'Operator','sin','Orientation','left');
    blk([S 'Math Operations/Gain'],'Mg',[700 10 740 40],'Gain',v(kg),'Orientation','left');
    blk([S 'Math Operations/Gain'],'Inv_J2',[650 170 690 200],'Gain',v(1/J2));
    blk([S 'Math Operations/Sum'],'Somme_phi',[740 170 770 200],'Inputs','+-','IconShape','round');
    blk([S 'Continuous/Integrator'],'Int_phi_point',[800 170 830 200]);
    % --- sorties ---
    blk([S 'Math Operations/Gain'],'Deg',[960 90 1000 120],'Gain','180/pi');
    blk([S 'Signal Routing/Mux'],'Mux',[1050 40 1055 220],'Inputs','3');
    blk([S 'Sinks/Scope'],'Scope',[1100 100 1160 160]);
    blk([S 'Sinks/To Workspace'],'Sauve_theta',[1010 250 1090 275],'VariableName','sim_theta','SaveFormat','Timeseries');
    blk([S 'Sinks/To Workspace'],'Sauve_phid',[1010 290 1090 315],'VariableName','sim_phid','SaveFormat','Timeseries');
    blk([S 'Sinks/To Workspace'],'Sauve_V',[1010 330 1090 355],'VariableName','sim_V','SaveFormat','Timeseries');
    lien = @(a,b) add_line(m,a,b,'autorouting','on');
    % chaine de commande
    lien('Int_theta/1','Etat_x/1'); lien('Int_theta_point/1','Etat_x/2'); lien('Int_phi_point/1','Etat_x/3');
    lien('Etat_x/1','ZOH/1'); lien('ZOH/1','Kr/1'); lien('Kr/1','Sat_V/1'); lien('Sat_V/1','Vm_moins_Eb/1');
    % MCC
    lien('Vm_moins_Eb/1','Electrique/1'); lien('Electrique/1','Kt/1'); lien('Kt/1','Sat_tau/1');
    lien('Sat_tau/1','Gravite_moins_tau/2');
    % OID
    lien('Int_theta/1','Sinus/1'); lien('Sinus/1','Mg/1'); lien('Mg/1','Gravite_moins_tau/1');
    lien('Gravite_moins_tau/1','Inv_Jp/1'); lien('Inv_Jp/1','Int_theta_point/1'); lien('Int_theta_point/1','Int_theta/1');
    lien('Sat_tau/1','Inv_J2/1'); lien('Inv_J2/1','Somme_phi/1'); lien('Inv_Jp/1','Somme_phi/2');
    lien('Somme_phi/1','Int_phi_point/1');
    lien('Int_phi_point/1','Kb/1'); lien('Kb/1','Vm_moins_Eb/2');
    % sorties
    lien('Int_theta/1','Deg/1'); lien('Deg/1','Mux/1'); lien('Int_phi_point/1','Mux/2'); lien('Sat_V/1','Mux/3');
    lien('Mux/1','Scope/1');
    lien('Int_theta/1','Sauve_theta/1'); lien('Int_phi_point/1','Sauve_phid/1'); lien('Sat_V/1','Sauve_V/1');
    save_system(m, fullfile(pwd,[m '.slx']));
end

function Pm = motor_model(P,tau_s,rpm)
    % modele equivalent ramene a la sortie du reducteur : tau = ku*u - be*w
    Pm = P;
    Pm.tau_s = tau_s;  Pm.wnl = rpm*2*pi/60;
    Pm.ku = tau_s/P.MAXU;  Pm.be = tau_s/Pm.wnl;
    Pm.mw0 = P.mw0;
end

function [A,B,Jp,J2,kg] = plant(mw,P)
    % Pendule inverse a roue de reaction autour de l'axe de roulis au sol.
    % Chassis fixe, seule la roue de reaction change de masse.
    J2 = P.kappa*mw;
    Jp = P.Jc + mw*P.l2^2;
    S  = P.Sc + mw*P.l2;
    kg = S*P.g;
    ag = kg/Jp;  iJ = 1/J2 + 1/Jp;
    A = [0 1 0; ag 0 P.be/Jp; -ag 0 -P.be*iJ];
    B = [0; -P.ku/Jp; P.ku*iJ];
end

function K = lqr_gain(A,B,P,wb)
    M  = expm([A B; zeros(1,4)]*P.Ts);             % discretisation ZOH exacte
    Ad = M(1:3,1:3);  Bd = M(1:3,4);
    Q  = diag([1/deg2rad(5)^2, 1/2^2, 1/wb^2]);    % regle de Bryson
    R  = 1/8^2;
    K  = -dlqr(Ad,Bd,Q,R);                         % u = K*x
end

function dx = rhs(x,u,Jp,J2,kg,P)
    tau  = P.ku*u - P.be*x(3);                     % couple moteur sur la roue
    tau  = max(-P.tau_s, min(P.tau_s, tau));       % limite de couple (calage)
    thdd = (kg*sin(x(1)) - tau)/Jp;
    wd   = tau/J2 - thdd;
    dx   = [x(2); thdd; wd];
end

function R = simulate(mw,th0_deg,T,P,wsvc,pid)
    [A,B,Jp,J2,kg] = plant(mw,P);
    Kr = lqr_gain(A,B,P,wsvc);
    if nargin < 6, pid = []; end
    R = integrate(mw,th0_deg,T,P,wsvc,Jp,J2,kg,Kr,pid,A,B);
end

function R = simulate_mismatch(P,th0_deg,T,facteur)
    % correcteur calcule sur le modele nominal ; systeme reel : k_g et J_p multiplies
    mw = P.mw0;
    [A,B,Jp,J2,kg] = plant(mw,P);
    Kr = lqr_gain(A,B,P,P.w_service);
    R = integrate(mw,th0_deg,T,P,P.w_service,Jp*facteur,J2,kg*facteur,Kr,[],A,B);
end

function R = integrate(~,th0_deg,T,P,wsvc,Jp,J2,kg,Kr,pid,~,~)
    N = round(T/P.Ts); h = P.Ts;
    X = zeros(N+1,3); U = zeros(N,1);
    x = [deg2rad(th0_deg); 0; 0]; X(1,:) = x';
    fell = false; nf = N; somme = 0;
    nr = P.retard;
    file_u = zeros(nr+1,1);
    for k = 1:N
        xm = x + [P.biais; 0; 0];                 % mesure de l'angle (biais capteur eventuel)
        if isempty(pid)
            uc = Kr*xm;
            usat = max(-P.MAXU, min(P.MAXU, uc));
        else
            uc = pid(1)*xm(1) + pid(2)*somme + pid(3)*xm(2);
            usat = max(-P.MAXU, min(P.MAXU, uc));
            if uc == usat || sign(uc) ~= sign(xm(1))     % anti-windup (clamping)
                somme = somme + xm(1)*h;
            end
        end
        file_u = [file_u(2:end); usat];
        u = file_u(1);  U(k) = u;
        k1 = rhs(x,        u,Jp,J2,kg,P);
        k2 = rhs(x+h/2*k1, u,Jp,J2,kg,P);
        k3 = rhs(x+h/2*k2, u,Jp,J2,kg,P);
        k4 = rhs(x+h*k3,   u,Jp,J2,kg,P);
        x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
        X(k+1,:) = x';
        if abs(x(1)) > deg2rad(P.fall_deg), fell = true; nf = k; break; end
    end
    R.t = (0:nf)'*P.Ts; R.x = X(1:nf+1,:); R.u = U(1:nf); R.fell = fell;
    R.wmax = max(abs(R.x(:,3)));
    i0 = find(sign(th0_deg)*R.x(:,1) <= 0, 1);
    if isempty(i0), R.t_cross = Inf; else, R.t_cross = R.t(i0); end
    tau = P.ku*R.u - P.be*R.x(1:end-1,3);
    R.taumax = max(abs(tau)); R.taurms = sqrt(mean(tau.^2));
    R.ok = ~fell && abs(rad2deg(R.x(end,1))) < 0.5 && R.wmax < wsvc && abs(R.x(end,3)) < 1.0;
end

function a = angle_max(mw,P,wsvc,T_rise,rapide)
    % plus grand theta0 (deg) pour lequel la simulation reussit (bissection)
    ok = @(th) test_ok(mw,th,P,wsvc,T_rise,rapide);
    lo = 0; hi = 25;
    if ~ok(0.5), a = 0; return; end
    lo = 0.5;
    if ok(hi), a = hi; return; end
    while hi-lo > 0.05
        mid = (lo+hi)/2;
        if ok(mid), lo = mid; else, hi = mid; end
    end
    a = lo;
end

function r = test_ok(mw,th,P,wsvc,T_rise,rapide)
    R = simulate(mw,th,3,P,wsvc);
    r = R.ok;
    if rapide, r = r && (R.t_cross <= T_rise); end
end

function [mi,ma] = intervalle(m_vec,am,th)
    idx = find(am >= th);
    if isempty(idx), mi = NaN; ma = NaN; else, mi = m_vec(idx(1)); ma = m_vec(idx(end)); end
end

function S = presizing(P,th0,T)
    % profil triangulaire de theta_dot (retour a la verticale en T)
    [~,~,Jp,J2,kg] = plant(P.mw0,P);
    t  = linspace(0,T,20001);
    th = zeros(size(t)); thd = th; thdd = th;
    m1 = t <= T/2;
    th(m1)  = th0*(1-2*t(m1).^2/T^2);      thd(m1)  = -4*th0/T^2*t(m1);      thdd(m1)  = -4*th0/T^2;
    th(~m1) = th0*2*(T-t(~m1)).^2/T^2;     thd(~m1) = -4*th0/T^2*(T-t(~m1)); thdd(~m1) =  4*th0/T^2;
    G   = kg*cumtrapz(t,th);                % kg * integrale de theta
    tau = kg*th - Jp*thdd;                  % couple sur la roue
    H   = G - Jp*thd;                       % moment cinetique absolu de la roue
    w   = H/J2 - thd;                       % vitesse RELATIVE (celle du moteur)
    S.tau_req = max(abs(tau));
    S.H_T2    = kg*5*th0*T/12 + Jp*2*th0/T;       % formule de la presentation (a T/2)
    S.H_max   = max(H);
    S.w_pic   = max(abs(w));
    ws = P.w_service;
    ok = ws - abs(thd) > 0;
    S.J2min   = max((G(ok) + Jp*abs(thd(ok)))./(ws - abs(thd(ok))));
    S.th_c    = rad2deg(P.tau_s/(kg + 4*Jp/T^2));
    % angle max (vitesse) : w_pic proportionnel a th0 -> mise a l'echelle exacte
    S.th_v    = rad2deg(th0)*ws/S.w_pic;
end

function verifier_traction(T,P)
    fprintf('\n=== Traction : Pololu 37D 19:1 + courroie ===\n');
    fprintf('M = %.2f kg, R_w = %.3f m, N = %.2f, eta = %.2f ; w_nl = %.2f rad/s, tau_s = %.3f N.m\n', ...
        T.M,T.Rw,T.N,T.eta,T.wnl,T.tau_s);
    fprintf('%-38s | %8s %9s %9s %8s | %s\n','cas','w_mot','tau_req','tau_dispo','marge','verdict');
    cas = {'Plat 5 km/h + acceleration 0.5 m/s2','Plat 5 km/h a vitesse constante','Pente 15%% a 3 km/h','Pente 15%% a 5 km/h','Pente 15%% a 5 km/h + acc. 0.5'};
    v  = [T.v T.v 3/3.6 T.v T.v];
    a  = [T.acc 0 0 0 T.acc];
    al = [0 0 T.alpha T.alpha T.alpha];
    for i = 1:numel(cas)
        om_w = v(i)/T.Rw;  om_m = T.N*om_w;
        F = T.M*P.g*(T.Cr*cos(al(i)) + sin(al(i))) + T.M*a(i);
        tau_req = F*T.Rw/(T.N*T.eta);
        tau_dis = T.tau_s*(1 - om_m/T.wnl);
        marge = (tau_dis - tau_req)/tau_req;
        if marge >= 0 && om_m <= T.wnl, vd = 'OK'; elseif marge >= -0.05, vd = 'marginal'; else, vd = 'ECHEC'; end
        fprintf('%-38s | %8.2f %9.4f %9.4f %+7.1f%% | %s\n', sprintf(cas{i}), om_m, tau_req, tau_dis, 100*marge, vd);
    end
    % plage de reduction N admissible (pente 15 % a 3 km/h puis a 5 km/h)
    for vv = [3/3.6 T.v]
        F  = T.M*P.g*(T.Cr*cos(T.alpha)+sin(T.alpha));
        om = vv/T.Rw;
        % tau_s*(1 - N om/wnl) >= F Rw/(N eta)  <=>  a N^2 + b N + c <= 0
        a2 = T.tau_s*om/T.wnl;  b2 = -T.tau_s;  c2 = F*T.Rw/T.eta;
        d  = b2^2 - 4*a2*c2;
        if d >= 0
            r = sort((-b2 + [-1 1]*sqrt(d))/(2*a2));
            fprintf('Plage de N admissible (pente 15%%, %.0f km/h) : [%.2f ; %.2f]\n', vv*3.6, r(1), r(2));
        else
            fprintf('Aucun N admissible (pente 15%%, %.0f km/h) avec R_w = %.3f m\n', vv*3.6, T.Rw);
        end
    end
    fprintf('Sensibilite a eta : ');
    for e = [0.8 0.9 0.95]
        om_m = T.N*T.v/T.Rw; F = T.M*P.g*(T.Cr*cos(T.alpha)+sin(T.alpha));
        fprintf('eta = %.2f -> marge pente 15%% a 5 km/h = %+.1f %% ; ', e, 100*(T.tau_s*(1-om_m/T.wnl)/(F*T.Rw/(T.N*e)) - 1));
    end
    fprintf('\n');
    % adherence
    N_ar = 0.6*T.M*P.g*cos(T.alpha);      % 60 %% du poids sur la roue arriere
    F = T.M*P.g*(T.Cr*cos(T.alpha)+sin(T.alpha)) + T.M*T.acc;
    fprintf('Adherence : F_traction (pente + acc.) = %.2f N ; mu requis = %.2f (roue arriere = 60 %% du poids)\n', F, F/N_ar);
end

function verifier_freinage(T,P)
    fprintf('\n=== Freinage (distance totale <= 0.5 m depuis l''ordre de freinage) ===\n');
    Dc = 0.5;
    for tR = [0.01 0.10]
        for cas = 1:2
            if cas==1, v = T.v; al = 0; nom = 'plat, 5 km/h'; else, v = 3/3.6; al = T.alpha; nom = 'descente 15 %, 3 km/h'; end
            DR = v*tR; a_req = v^2/(2*(Dc-DR));
            F = T.M*(P.g*sin(al) + a_req);                 % force de freinage a la roue
            tau_w = F*T.Rw;
            tau_m = tau_w/(T.N*T.eta);                     % couple equivalent a l'arbre du moteur
            om_m  = T.N*v/T.Rw;
            tau_inv_fin = T.tau_s;                         % contre-courant a l'arret : tau_s
            tau_inv_deb = T.tau_s*(1 + om_m/T.wnl);        % contre-courant a vitesse initiale
            N_ar = 0.6*T.M*P.g*cos(al);
            fprintf('t_R = %.2f s, %-22s : D_R = %.3f m, a = %.2f m/s2, F = %.2f N, tau_roue = %.3f N.m, tau_moteur = %.3f N.m | dispo %.3f (debut) / %.3f (arret) N.m | mu requis (roue AR) = %.2f\n', ...
                tR, nom, DR, a_req, F, tau_w, tau_m, tau_inv_deb, tau_inv_fin, F/N_ar);
        end
    end
    fprintf('Courant en contre-courant a 5 km/h : I = (Vn + Ke*w)/R ~ %.1f A (a limiter a 5.5 A par le driver)\n', ...
        (12 + 12*(T.N*T.v/T.Rw)/T.wnl)/(12/5.5));
end

function verifier_direction(T,P)
    fprintf('\n=== Direction : servomoteur Futaba S-U400 ===\n');
    D.tau_s = 98.6*0.00706155;                 % 98.6 oz.in a 6.6 V -> 0.696 N.m (109.7 oz.in a 7.4 V -> 0.775 N.m)
    D.w_s   = (60*pi/180)/0.14;                % 0.14 s/60 deg a 6.6 V -> 7.48 rad/s
    D.eta   = 0.90;                            % courroie
    M = T.M;  N_av = 0.4*M*P.g;                % 40 % du poids sur la roue avant
    mu = 0.7; r_eq = 0.05;                     % frottement de pivotement, bras equivalent conservatif
    T_br = mu*N_av*r_eq;                       % [N.m] (axe de direction vertical : pas de chasse)
    % couple gyroscopique de la roue avant : I_wf*(v/R_f)*phi_dot (axe de rotation propre latéral x vitesse de roulis)
    m_f = 0.30; R_f = T.Rw; I_wf = m_f*R_f^2;  % [A CONFIRMER : masse/inertie de la roue avant]
    phi_dot = 1.05;                            % vitesse de roulis max [rad/s] (simulation : ~1 rad/s)
    k_s = 2;                                   % coefficient de securite
    tau_g = k_s*I_wf*(T.v/R_f)*phi_dot;
    T_req = T_br + tau_g;
    d_max = deg2rad(30); t_br = 0.5; w_dir = d_max/t_br;
    fprintf('T_pivotement = %.3f N.m ; couple gyroscopique (k_s = %d) = %.3f N.m ; total a la roue = %.3f N.m\n', T_br, k_s, tau_g, T_req);
    for N = [1 2]
        tau_mot = T_req/(N*D.eta);  w_mot = N*w_dir;
        fprintf('N_dir = %d : couple servo = %.3f N.m (%.0f %% du calage %.3f ; critere <= 70 %%) ; vitesse requise %.2f rad/s (max servo %.2f) -> %s\n', ...
            N, tau_mot, 100*tau_mot/D.tau_s, D.tau_s, w_mot, D.w_s, verdict(tau_mot<=0.7*D.tau_s && w_mot<=D.w_s));
    end
    fprintf('Alimentation du servo : 6.6-7.4 V -> regulateur dedie (la batterie 4S fournit 14.8 V)\n');
end

function s = verdict(c)
    if c, s = 'OK'; else, s = 'NON'; end
end

function verifier_energie(P)
    fprintf('\n=== Energie et alimentation ===\n');
    E_bat = 14.8*10;                                   % Wh (4S 10000 mAh)
    P_moy = 60;                                        % W, bilan majorant (moteurs + Pi 5 + HAT + capteurs)
    fprintf('Batterie 14.8 V x 10 Ah = %.0f Wh ; autonomie avec %.0f W = %.0f min (cahier des charges : 20 min)\n', ...
        E_bat, P_moy, 60*E_bat/P_moy);
    fprintf('Courants de calage : 2 x 5.5 A (37D) < 10 A du MDD10A (par canal) -> OK ; limiter le rapport cyclique a 12/Vbat = %.2f (14.8 V) / %.2f (16.8 V)\n', ...
        12/14.8, 12/16.8);
    fprintf('Convertisseur LM2596 : 3 A max, soit 15 W a 5 V < besoin Raspberry Pi 5 + AI HAT+ (alim. 5 V/5 A recommandee) -> convertisseur a remplacer\n');
end
