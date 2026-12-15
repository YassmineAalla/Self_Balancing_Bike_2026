
%% =====================================================================
%%  Gr5 - Moto auto-equilibree a roue de reaction
%%  Dimensionnement des actionneurs + asservissement (LQR) + modele Simulink
%% =====================================================================
%  Contenu
%    1. Parametres mecaniques (CAO) et moteur de la roue de reaction
%    2. Modele linearise + LQR discret
%    3. Pre-dimensionnement analytique (profil triangulaire de theta_dot)
%    4. Validation par simulation de la boucle discrete (+/-10 deg)
%    5. Masse de la roue de reaction, choix du motoreducteur
%    6. Robustesse (retard, erreur de modele, seuil de service, tension, charge)
%    7. PID vs LQR (depart a 10 deg, puis poussees sur la moto)
%    8. Traction, freinage, direction, energie
%    9. Modeles Simulink simples du LQR et du PID (meme bloc State-Space)
%       + essai de perturbation (3 poussees) : LQR et PID simules dans Simulink (perturbation_pid_lqr.png)
%  Les valeurs marquees [A CONFIRMER] sont des hypotheses a remplacer par
%  les valeurs lues sur la CAO SolidWorks.
%  Necessite : Control System Toolbox (dlqr) ; Simulink pour la section 9.
% ======================================================================
clear; close all; clc
try, pkg load control; catch, end            %#ok<*CTCH> (Octave seulement)
ici = fileparts(mfilename('fullpath')); if isempty(ici), ici = pwd; end
cd(ici);
do_plots       = true;     % false : calculs seuls (sans figures)
lancer_simulink = true;    % true : construit et simule pendule_lqr_simple.slx et pendule_pid_simple.slx (section 9)

%% ======================================================================
%% 1. PARAMETRES MECANIQUES (CAO SolidWorks) ET MOTEUR
%% ======================================================================
P.g     = 9.81;
P.m_p   = 3.00;            % masse totale, roue de reaction incluse [kg] (CAO SolidWorks, version 13/12/2026)
P.l_cm  = 0.10314;         % hauteur du centre de masse total [m]
P.J_O   = 0.045491;        % inertie totale autour de l'axe de roulis au sol [kg.m^2]
P.mw0   = 0.70531;         % masse de la roue de reaction CAO [kg]
P.J20   = 0.004737921;     % inertie axiale de la roue CAO [kg.m^2]
P.l2    = 0.1401;          % hauteur du centre (axe) de la roue de reaction [m]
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
% Critere de chute : plus de valeur arbitraire (45 deg). La moto est perdue des que
% le couple de gravite k_g*sin(theta) depasse le couple maximal du moteur tau_max :
%   theta_chute = asin(tau_max / k_g)       (voir fonction seuil_chute)
% Au-dela, theta'' > 0 vers l'exterieur quel que soit la commande : retour impossible.
P.tau_boite = 25*0.0980665;     % couple instantane max admissible par la boite 37D (fiche Pololu : 25 kgf.cm) [N.m]
P.retard   = 0;                 % retard pur en nombre d'echantillons
% Perturbation : poussee laterale sur la moto = couple exterieur sur le chassis (N.m),
% en creneaux de duree P.pert_duree, aux instants P.pert_instants (0 = pas de perturbation)
P.pert_couple   = 0;            % [N.m]
P.pert_duree    = 0.1;          % [s]
P.pert_instants = [1 4 7];      % [s]
P.k_service = 0.95;             % w_service = k_service * w_nl
T_rise  = 0.5;                  % temps de retour impose [s]
th_spec = 10;                   % inclinaison initiale du cahier des charges [deg]

% Catalogue : nom, couple de calage [N.m], vitesse a vide [tr/min], source
% Fiche Pololu 37D 12 V (pololu.com, categorie 271) : courant de calage 5,5 A pour tous les rapports.
% Les couples de calage sont extrapoles par Pololu ; la boite limite le couple instantane a 25 kgf.cm.
cat_m(1).nom='19:1';  cat_m(1).tau=8.5*0.0980665; cat_m(1).rpm=530; cat_m(1).src='fiche Pololu';
cat_m(2).nom='30:1';  cat_m(2).tau=14*0.0980665;  cat_m(2).rpm=330; cat_m(2).src='fiche Pololu';
cat_m(3).nom='50:1';  cat_m(3).tau=21*0.0980665;  cat_m(3).rpm=200; cat_m(3).src='fiche Pololu';
cat_m(4).nom='70:1';  cat_m(4).tau=27*0.0980665;  cat_m(4).rpm=150; cat_m(4).src='fiche Pololu (couple limite par la boite)';
cat_m(5).nom='100:1'; cat_m(5).tau=34*0.0980665;  cat_m(5).rpm=100; cat_m(5).src='fiche Pololu (couple limite par la boite)';
i_roue = 2;                                    % moteur retenu pour la roue de reaction : 30:1
Pm = motor_model(P, cat_m(i_roue).tau, cat_m(i_roue).rpm);
Pm.w_service = P.k_service*Pm.wnl;
fprintf('\n=== Moteur roue de reaction %s ===\n', cat_m(i_roue).nom);
fprintf('k_u = %.5f N.m/V, b_e = %.5f N.m.s/rad, w_nl = %.2f rad/s, tau_s = %.4f N.m, w_service = %.2f rad/s\n', ...
    Pm.ku, Pm.be, Pm.wnl, Pm.tau_s, Pm.w_service);
[~,~,~,~,kg0] = plant(Pm.mw0,Pm);
fprintf('Seuil de chute : theta_chute = asin(tau_max/k_g) = asin(%.3f/%.3f) = %.1f deg\n', Pm.tau_max, kg0, seuil_chute(Pm.tau_max,kg0));
% Parametres electriques equivalents (pour information : k_u = Kt/Ra, b_e = Kt*Kb/Ra)
Mot.Ra = 12/5.5;                       % [ohm] 12 V / 5.5 A (courant de calage, fiche)
Mot.Kt = Pm.tau_s/5.5;                 % [N.m/A]
Mot.Kb = 12/Pm.wnl;                    % [V.s/rad]
fprintf('Ra = %.3f ohm, Kt = %.4f N.m/A, Kb = %.4f V.s/rad (k_u = Kt/Ra = %.4f, b_e = Kt*Kb/Ra = %.4f)\n', ...
    Mot.Ra, Mot.Kt, Mot.Kb, Mot.Kt/Mot.Ra, Mot.Kt*Mot.Kb/Mot.Ra);
% L'inductance La (~1 mH) est negligee : constante electrique La/Ra ~ 0,5 ms << 1/8,6 s du roulis.

%% ======================================================================
%% 2. MODELE LINEARISE ET LQR DISCRET
%% ======================================================================
[A,B,Jp,J2,kg] = plant(Pm.mw0,Pm);
Kr = lqr_gain(A,B,Pm,Pm.w_service);
pd = eig(expm((A+B*Kr)*Pm.Ts));
fprintf('\n=== Modele linearise ===\n');
fprintf('J_p = %.4e kg.m^2, J_2 = %.4e kg.m^2, k_g = %.4f N.m/rad, pole instable = %.2f rad/s\n', Jp, J2, kg, sqrt(kg/Jp));
fprintf('Regle de Bryson : theta_max = 5 deg, theta_dot_max = 2 rad/s, w_max = w_service = %.1f rad/s, u_max = 8 V\n', Pm.w_service);
fprintf('  -> Q = diag(%.1f, %.2f, %.2e), R = %.4f\n', 1/deg2rad(5)^2, 1/2^2, 1/Pm.w_service^2, 1/8^2);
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
%% 4. SIMULATION DE LA BOUCLE LQR DISCRETE, +/- theta0
%% ======================================================================
fprintf('\n=== Simulation de la boucle LQR discrete (Ts = %.1f ms) ===\n', P.Ts*1e3);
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
fprintf('%6s | %11s | %12s %14s\n','m_w','theta_chute','theta0,max','theta0,max<=0.5s');
for b = 1:numel(m_vec)
    [~,~,~,~,kgb] = plant(m_vec(b),Pm);
    fprintf('%6.2f | %11.1f | %12.2f %14.2f\n', m_vec(b), seuil_chute(Pm.tau_max,kgb), amv(b), amv_f(b));
end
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
fprintf('%-6s | %8s %8s %8s %11s | %12s\n','moteur','tau_s','tau_max','w_nl','theta_chute','theta0,max');
for k = 1:numel(cat_m)
    Pk = motor_model(P,cat_m(k).tau,cat_m(k).rpm); Pk.w_service = P.k_service*Pk.wnl;
    [~,~,~,~,kgk] = plant(Pk.mw0,Pk);
    fprintf('%-6s | %8.3f %8.3f %8.2f %11.1f | %12.2f\n', cat_m(k).nom, Pk.tau_s, Pk.tau_max, Pk.wnl, seuil_chute(Pk.tau_max,kgk), angle_max(Pk.mw0,Pk,Pk.w_service,T_rise,false));
end

%% ======================================================================
%% 6. ROBUSTESSE (retard, erreur de modele, seuil de service, tension, charge)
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
% Tension reelle de la batterie : la fiche Pololu est donnee a 12 V ; tau_s et w_nl sont
% proportionnels a la tension (k_u = Kt/Ra et b_e = Kt*Kb/Ra ne changent pas).
% 12,6 V = 3S pleine charge, 11,1 V = 3S nominal, 10,5 V = 3S en fin de decharge (partie V du dossier).
fprintf('Tension batterie (30:1) :');
for U = [12.6 12 11.1 10.5]
    Pu = motor_model(P, cat_m(i_roue).tau*U/12, cat_m(i_roue).rpm*U/12); Pu.MAXU = U;
    Pu.ku = Pu.tau_s/U; Pu.w_service = P.k_service*Pu.wnl;
    fprintf(' %.1f V -> %.2f deg ;', U, angle_max(Pu.mw0,Pu,Pu.w_service,T_rise,false));
end
fprintf('\n');
% Charge utile de 500 g (exigence 1.4.3) posee a la hauteur h au-dessus de l'axe de roulis
for h = [0.10 0.15]
    Pc = Pm; Pc.Jc = Pm.Jc + 0.5*h^2; Pc.Sc = Pm.Sc + 0.5*h;
    fprintf('Charge 0,5 kg a h = %.2f m : theta0,max = %.2f deg', h, angle_max(Pc.mw0,Pc,Pc.w_service,T_rise,false));
    Pu = motor_model(Pc, cat_m(i_roue).tau*11.1/12, cat_m(i_roue).rpm*11.1/12); Pu.MAXU = 11.1;
    Pu.ku = Pu.tau_s/11.1; Pu.w_service = P.k_service*Pu.wnl;
    fprintf(' (12 V) ; %.2f deg (11,1 V)\n', angle_max(Pu.mw0,Pu,Pu.w_service,T_rise,false));
end

%% ======================================================================
%% 7. PID vs LQR (theta0 = 10 deg)
%% ======================================================================
pid = [80 400 3];                         % Kp [V/rad], Ki [V/rad.s], Kd [V.s/rad] (voir simulation_simple_PID.m)
Rl = simulate(Pm.mw0, th_spec, 5, Pm, Pm.w_service);
Rp = simulate(Pm.mw0, th_spec, 5, Pm, Pm.w_service, pid);
fprintf('\n=== PID vs LQR (theta0 = %d deg) ===\n', th_spec);
fprintf('Fin a 5 s - LQR : theta = %.2f deg, w = %.1f rad/s ; PID : theta = %.2f deg, w = %.1f rad/s (w_max = %.1f)\n', ...
    rad2deg(Rl.x(end,1)), Rl.x(end,3), rad2deg(Rp.x(end,1)), Rp.x(end,3), Rp.wmax);
% Perturbation : 3 poussees identiques de 0,3 N.m pendant 0,1 s (t = 1, 4 et 7 s), moto
% au depart droite et immobile. Meme essai dans Simulink en section 9 (figure).
Q_ = Pm; Q_.pert_couple = 0.3;
for c = 1:2
    if c == 1, Rq = simulate(Q_.mw0, 0, 10, Q_, Q_.w_service); nom = 'LQR';
    else,      Rq = simulate(Q_.mw0, 0, 10, Q_, Q_.w_service, pid); nom = 'PID'; end
    k4 = find(Rq.t >= 3.9, 1); k7 = find(Rq.t >= 6.9, 1);
    w4 = NaN; w7 = NaN; if ~isempty(k4), w4 = Rq.x(k4,3); end; if ~isempty(k7), w7 = Rq.x(k7,3); end
    fprintf('%s, 3 poussees de 0,3 N.m : chute = %d (t = %.2f s) ; |theta|max = %.2f deg ; w avant 2e / 3e poussee = %.2f / %.2f rad/s\n', ...
        nom, Rq.fell, Rq.t(end), max(abs(rad2deg(Rq.x(:,1)))), w4, w7);
end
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
% Avec la charge utile de 500 g (exigence 1.4.3) et la batterie 3S a 11,1 V (partie V du dossier)
T2 = T; T2.M = P.m_p + 0.5;
T2.tau_s = T.tau_s*11.1/12; T2.wnl = T.wnl*11.1/12;
fprintf('\n--- Cas charge : M = %.1f kg, batterie 11,1 V ---', T2.M);
verifier_traction(T2,P);
verifier_freinage(T,P);
verifier_direction(T,P);
verifier_energie(P);

%% ======================================================================
%% 9. MODELES SIMULINK SIMPLES (LQR et PID) + ESSAI DE PERTURBATION
%% ======================================================================
% Les deux modeles utilisent le MEME bloc State-Space que le script, avec deux entrees :
%   u (tension) et p (couple de perturbation sur le chassis) : x' = A x + [B Bp] [u ; p]
%   pendule_lqr_simple.slx : x -> ZOH (Ts) -> Kr*u -> saturation +/-12 V -> Mux(u, p) -> State-Space
%   pendule_pid_simple.slx : theta - consigne -> PID (sature +/-12 V) -> Mux(u, p) -> State-Space
% Le modele lineaire suffit : le script verifie que la limite de couple |ku u - be w| <= tau_max
% n'est jamais atteinte avec le 30:1 (memes resultats avec ou sans), et sin(theta) ~ theta a 1,2 %
% pres a 15 deg. Les courbes sont coupees a la chute (|theta| > theta_chute).
Ts = P.Ts; MAXU = P.MAXU; x0 = [deg2rad(th_spec);0;0]; Bp = [0; 1/Jp; -1/Jp]; %#ok<NASGU>
save('parametres_simulink.mat','A','B','Bp','Kr','Ts','x0','MAXU','pid');
fprintf('\nparametres_simulink.mat ecrit (A, B, Bp, Kr, Ts, x0, MAXU, pid)\n');
if lancer_simulink
    try
        [~,~,~,~,kgb] = plant(Pm.mw0,Pm); thc = seuil_chute(Pm.tau_max,kgb);
        m  = construire_simulink_lqr(A,B,Bp,Kr,Pm.Ts,Pm.MAXU,th_spec,5);
        mp = construire_simulink_pid(A,B,Bp,pid,Pm.MAXU,th_spec,5);
        % ---- Essai 1 : depart a +/-10 deg, LQR dans Simulink (une courbe par depart) ----
        if do_plots
            figure('Color','w','Position',[160 100 1000 650]); tl = tiledlayout(3,1,'TileSpacing','compact');
            etiq = {'\theta (deg)','vitesse roue relative w (rad/s)','tension u (V)'};
            for j = 1:3, ax2(j) = nexttile; hold on; grid on; ylabel(etiq{j}); end %#ok<SAGROW>
        end
        for s = 1:2
            ang = th_spec*(3-2*s);
            set_param([m '/Moto'],'X0',mat2str([deg2rad(ang);0;0],10));
            [t,th,w,~,V] = jusqua_chute(sim(m), thc);
            fprintf('Simulink LQR, depart %+3d deg : theta(5 s) = %+.3f deg ; |w|max = %.1f rad/s (script : %.1f) ; |u|max = %.1f V\n', ...
                ang, th(end), max(abs(w)), Rsave{s}.wmax, max(abs(V)));
            if do_plots
                plot(ax2(1),t,th,'LineWidth',1.4); plot(ax2(2),t,w,'LineWidth',1.4); plot(ax2(3),t,V,'LineWidth',1.4);
            end
        end
        if do_plots
            legend(ax2(1),{sprintf('%+d deg',th_spec),sprintf('%+d deg',-th_spec)});
            xlabel(ax2(3),'t (s)'); title(tl,'LQR simule dans Simulink (pendule\_lqr\_simple.slx), depart a +/-10 deg');
            exportgraphics(gcf,'simulink_lqr.png','Resolution',200);
        end
        % ---- Essai 2 : perturbation, depart a 0 deg, 10 s : LQR et PID ----
        % 3 poussees identiques sur la moto : couple de 0,3 N.m pendant 0,1 s a t = 1, 4 et 7 s
        for mm = {m, mp}
            set_param([mm{1} '/Moto'],'X0','[0;0;0]'); set_param(mm{1},'StopTime','10');
            set_param([mm{1} '/Perturbation'],'Amplitude','0.3');
        end
        [tL,thL,wL,tcL] = jusqua_chute(sim(m), thc);
        [tP,thP,wP,tcP] = jusqua_chute(sim(mp), thc);
        fprintf('Simulink, 3 poussees - LQR : chute a t = %.2f s (Inf = pas de chute) ; |theta|max = %.2f deg ; w(10 s) = %.2f rad/s\n', tcL, max(abs(thL)), wL(end));
        fprintf('Simulink, 3 poussees - PID : chute a t = %.2f s (Inf = pas de chute) ; |theta|max = %.2f deg ; |w|max = %.1f rad/s (w_nl = %.1f)\n', tcP, max(abs(thP)), max(abs(wP)), Pm.wnl);
        if do_plots
            figure('Color','w','Position',[160 100 900 560]); tl = tiledlayout(2,1,'TileSpacing','compact');
            nexttile; hold on; grid on;
            plot(tL,thL,'LineWidth',1.5); plot(tP,thP,'LineWidth',1.5);
            if isfinite(tcP), plot(tP(end),thP(end),'x','MarkerSize',10,'LineWidth',2,'Color',[0.85 0.33 0.1]); end
            xline([1 4 7],':','poussee'); yline(-thc,'r--'); ylim([-thc-3 5]); xlim([0 10]); ylabel('\theta (deg)');
            legend('LQR','PID','Location','southwest');
            nexttile; hold on; grid on;
            plot(tL,wL,'LineWidth',1.5); plot(tP,wP,'LineWidth',1.5); xlim([0 10]);
            yline(-Pm.wnl,'k--','-w_{nl}'); xline([1 4 7],':');
            ylabel('vitesse roue w (rad/s)'); xlabel('t (s)');
            title(tl,'3 poussees de 0,3 N.m pendant 0,1 s : le LQR revient au repos, la roue du PID s''emballe');
            exportgraphics(gcf,'perturbation_pid_lqr.png','Resolution',200);
        end
        % remise a l'etat nominal (depart a +10 deg, sans perturbation) et ouverture des deux modeles
        for mm = {m, mp}
            set_param([mm{1} '/Perturbation'],'Amplitude','0'); set_param([mm{1} '/Moto'],'X0',mat2str(x0,10));
            set_param(mm{1},'StopTime','5'); save_system(mm{1}); open_system(mm{1});
        end
    catch err
        fprintf('Section Simulink ignoree (%s)\n', err.message);
    end
end

%% ======================================================================
%% FONCTIONS LOCALES
%% ======================================================================
function m = construire_simulink_lqr(A,B,Bp,Kr,Ts,MAXU,theta0_deg,tfin)
    % Modele SIMPLE (schema du rapport) :
    %   Moto (State-Space : x' = A x + [B Bp] [u ; p], y = x) -> ZOH (Ts) -> Kr*u -> Saturation -> Mux -> Moto
    % p = couple de perturbation sur le chassis (bloc Perturbation, amplitude 0 par defaut).
    % Sorties : Scope (motor_voltage, pendulum_angle, pendulum_velocity, motor_velocity)
    % et To Workspace (sim_x = [theta theta' w], sim_u = tension saturee).
    m = 'pendule_lqr_simple';
    if bdIsLoaded(m), close_system(m,0); end
    new_system(m); open_system(m);
    set_param(m,'Solver','ode45','StopTime',num2str(tfin),'MaxStep','1e-3');
    blk = @(src,nom,pos,varargin) add_block(src,[m '/' nom],'Position',pos,varargin{:});
    S = 'simulink/';
    blk([S 'Math Operations/Gain'],'Kr*u',[120 245 200 285],'Gain',mat2str(Kr,10),'Multiplication','Matrix(K*u)');
    blk([S 'Discontinuities/Saturation'],'Saturation',[240 250 280 280],'UpperLimit',num2str(MAXU),'LowerLimit',num2str(-MAXU));
    ajouter_perturbation(m,[230 330 290 360]);
    blk([S 'Signal Routing/Mux'],'Entrees',[320 240 325 340],'Inputs','2');
    blk([S 'Continuous/State-Space'],'Moto',[380 220 560 310],'A',mat2str(A,10),'B',mat2str([B Bp],10), ...
        'C','eye(3)','D','zeros(3,2)','X0',mat2str([deg2rad(theta0_deg);0;0],10));
    blk([S 'Discrete/Zero-Order Hold'],'ZOH',[440 420 480 450],'SampleTime',num2str(Ts,10),'Orientation','left');
    blk([S 'Signal Routing/Mux'],'Mux_u',[270 150 275 190],'Inputs','2');
    blk([S 'Signal Routing/Demux'],'Demux',[680 200 685 320],'Outputs','3');
    blk([S 'Sinks/Scope'],'Scope',[800 120 860 340],'NumInputPorts','4');
    blk([S 'Sinks/To Workspace'],'Sauve_x',[680 380 760 405],'VariableName','sim_x','SaveFormat','Timeseries');
    blk([S 'Sinks/To Workspace'],'Sauve_u',[680 430 760 455],'VariableName','sim_u','SaveFormat','Timeseries');
    lien = @(a,b) add_line(m,a,b,'autorouting','on');
    lien('Kr*u/1','Saturation/1'); lien('Kr*u/1','Mux_u/1'); lien('Saturation/1','Mux_u/2');
    lien('Saturation/1','Entrees/1'); lien('Perturbation/1','Entrees/2'); lien('Entrees/1','Moto/1');
    lien('Moto/1','ZOH/1'); lien('ZOH/1','Kr*u/1');
    nommer(lien('Mux_u/1','Scope/1'),'motor_voltage');
    lien('Moto/1','Demux/1');
    nommer(lien('Demux/1','Scope/2'),'pendulum_angle');
    nommer(lien('Demux/2','Scope/3'),'pendulum_velocity');
    nommer(lien('Demux/3','Scope/4'),'motor_velocity');
    lien('Moto/1','Sauve_x/1'); lien('Saturation/1','Sauve_u/1');
    save_system(m, fullfile(pwd,[m '.slx']));
end

function m = construire_simulink_pid(A,B,Bp,pid,MAXU,theta0_deg,tfin)
    % Modele SIMPLE, meme partie physique que le LQR (bloc State-Space identique) :
    %   e = theta - consigne -> PID (filtre N = 100, sortie saturee +/-12 V,
    %   anti-emballement par clamping) -> Mux(u, p) -> Moto (State-Space) -> Demux -> theta
    % Le PID ne lit que l'angle (sortie 1 du Demux) : c'est toute la difference avec le LQR.
    m = 'pendule_pid_simple';
    if bdIsLoaded(m), close_system(m,0); end
    new_system(m); open_system(m);
    set_param(m,'Solver','ode45','StopTime',num2str(tfin),'MaxStep','1e-3');
    blk = @(src,nom,pos,varargin) add_block(src,[m '/' nom],'Position',pos,varargin{:});
    S = 'simulink/';
    blk([S 'Sources/Constant'],'Consigne',[20 180 70 210],'Value','0');
    blk([S 'Math Operations/Sum'],'Erreur',[120 250 150 280],'Inputs','-+','IconShape','round');
    blk([S 'Continuous/PID Controller'],'PID',[190 240 270 290],'P',num2str(pid(1),10),'I',num2str(pid(2),10), ...
        'D',num2str(pid(3),10),'N','100','LimitOutput','on','UpperSaturationLimit',num2str(MAXU), ...
        'LowerSaturationLimit',num2str(-MAXU),'AntiWindupMode','clamping');
    ajouter_perturbation(m,[230 330 290 360]);
    blk([S 'Signal Routing/Mux'],'Entrees',[320 240 325 340],'Inputs','2');
    blk([S 'Continuous/State-Space'],'Moto',[380 220 560 310],'A',mat2str(A,10),'B',mat2str([B Bp],10), ...
        'C','eye(3)','D','zeros(3,2)','X0',mat2str([deg2rad(theta0_deg);0;0],10));
    blk([S 'Signal Routing/Demux'],'Demux',[640 200 645 320],'Outputs','3');
    blk([S 'Sinks/Scope'],'Scope',[800 120 860 340],'NumInputPorts','4');
    blk([S 'Sinks/To Workspace'],'Sauve_x',[640 380 720 405],'VariableName','sim_x','SaveFormat','Timeseries');
    blk([S 'Sinks/To Workspace'],'Sauve_u',[640 430 720 455],'VariableName','sim_u','SaveFormat','Timeseries');
    lien = @(a,b) add_line(m,a,b,'autorouting','on');
    lien('Consigne/1','Erreur/1'); lien('Erreur/1','PID/1');
    lien('PID/1','Entrees/1'); lien('Perturbation/1','Entrees/2'); lien('Entrees/1','Moto/1');
    lien('Moto/1','Demux/1');
    lien('Demux/1','Erreur/2');                                  % retour : l'angle seul
    nommer(lien('PID/1','Scope/1'),'motor_voltage');
    nommer(lien('Demux/1','Scope/2'),'pendulum_angle');
    nommer(lien('Demux/2','Scope/3'),'pendulum_velocity');
    nommer(lien('Demux/3','Scope/4'),'motor_velocity');
    lien('Moto/1','Sauve_x/1'); lien('PID/1','Sauve_u/1');
    save_system(m, fullfile(pwd,[m '.slx']));
end

function ajouter_perturbation(m,pos)
    % Poussee sur la moto : creneaux de 0,1 s toutes les 3 s a partir de t = 1 s
    % (soit t = 1, 4 et 7 s sur 10 s). Amplitude en N.m, 0 par defaut (pas de perturbation).
    add_block('simulink/Sources/Pulse Generator',[m '/Perturbation'],'Position',pos, ...
        'PulseType','Time based','Amplitude','0','Period','3','PulseWidth',num2str(100*0.1/3,10),'PhaseDelay','1');
end

function nommer(h,nom)
    set_param(h,'Name',nom);
end

function [t,th,w,t_chute,u] = jusqua_chute(out,th_chute_deg)
    % courbes Simulink (theta en deg, w, u) coupees a la chute (|theta| > theta_chute) :
    % au-dela, la moto est au sol et le modele n'a plus de sens physique
    t = out.sim_x.Time; X = squeeze(out.sim_x.Data);
    if size(X,1) ~= numel(t), X = X.'; end
    th = rad2deg(X(:,1)); w = X(:,3); u = squeeze(out.sim_u.Data); u = u(:);
    k = find(abs(th) > th_chute_deg, 1);
    if isempty(k), t_chute = Inf; else, t_chute = t(k); t = t(1:k); th = th(1:k); w = w(1:k); u = u(1:k); end
end

function p = perturbation(t,P)
    % couple de perturbation sur le chassis a l'instant t (creneaux de P.pert_duree aux instants P.pert_instants)
    p = 0;
    if P.pert_couple ~= 0 && any(t >= P.pert_instants & t < P.pert_instants + P.pert_duree), p = P.pert_couple; end
end

function Pm = motor_model(P,tau_s,rpm)
    % modele equivalent ramene a la sortie du reducteur : tau = ku*u - be*w
    Pm = P;
    Pm.tau_s = tau_s;  Pm.wnl = rpm*2*pi/60;
    Pm.ku = tau_s/P.MAXU;  Pm.be = tau_s/Pm.wnl;
    Pm.mw0 = P.mw0;
    Pm.tau_max = min(tau_s, P.tau_boite);  % couple reellement disponible (calage ou limite de la boite)
end

function th = seuil_chute(tau_max,kg)
    % angle (deg) au-dela duquel le couple de gravite k_g*sin(theta) depasse le couple
    % maximal du moteur : la moto ne peut plus etre redressee.
    th = rad2deg(asin(min(1, tau_max/kg)));
end

function [A,B,Jp,J2,kg] = plant(mw,P)
    % Pendule inverse a roue de reaction autour de l'axe de roulis au sol.
    % Chassis fixe, seule la roue de reaction change de masse.
    J2 = P.kappa*mw;
    Jp = P.Jc + mw*P.l2^2;
    S  = P.Sc + mw*P.l2;
    kg = S*P.g;
    [A,B] = matrices(Jp,J2,kg,P);
end

function [A,B] = matrices(Jp,J2,kg,P)
    % modele linearise, etat x = [theta; theta'; w], entree u (tension)
    ag = kg/Jp;  iJ = 1/J2 + 1/Jp;
    A = [0 1 0; ag 0 P.be/Jp; -ag 0 -P.be*iJ];
    B = [0; -P.ku/Jp; P.ku*iJ];
end

function [Ad,Bd] = discretiser(A,B,Ts)
    % discretisation exacte avec bloqueur d'ordre zero (u constant sur Ts)
    M  = expm([A B; zeros(1,4)]*Ts);
    Ad = M(1:3,1:3);  Bd = M(1:3,4);
end

function K = lqr_gain(A,B,P,wb)
    [Ad,Bd] = discretiser(A,B,P.Ts);
    % Regle de Bryson : chaque grandeur est divisee par l'ecart maximal que l'on
    % accepte pour elle, Q = diag(1/x_max^2), R = 1/u_max^2. Ainsi chaque terme du
    % critere J = sum(x'Qx + u'Ru) vaut 1 quand la grandeur atteint sa limite :
    %   theta_max = 5 deg, theta_dot_max = 2 rad/s, w_max = w_service, u_max = 8 V.
    % Diminuer un x_max (ou u_max) rend la regulation de cette grandeur plus serree.
    Q  = diag([1/deg2rad(5)^2, 1/2^2, 1/wb^2]);
    R  = 1/8^2;
    K  = -dlqr(Ad,Bd,Q,R);                         % u = K*x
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
    % Simulation du modele discret de la boucle LQR : x(k+1) = Ad x(k) + Bd u(k),
    % u constant sur chaque periode Ts (exactement ce que fait le calculateur).
    % Ad, Bd sont ceux du systeme REEL simule (Jp, J2, kg), le gain Kr celui du modele nominal.
    [A,B] = matrices(Jp,J2,kg,P);
    [Ad,Bd] = discretiser(A,B,P.Ts);
    [~,Bp]  = discretiser(A,[0; 1/Jp; -1/Jp],P.Ts);  % entree de perturbation (couple sur le chassis)
    N = round(T/P.Ts); h = P.Ts;
    X = zeros(N+1,3); U = zeros(N,1);
    x = [deg2rad(th0_deg); 0; 0]; X(1,:) = x';
    th_chute = deg2rad(seuil_chute(P.tau_max, kg));   % kg = gain de gravite REEL du cas simule
    fell = false; nf = N; somme = 0;
    nr = P.retard;
    file_u = zeros(nr+1,1);
    for k = 1:N
        xm = x;                                   % etat mesure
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
        u = file_u(1);
        % limite de couple (calage ou boite) : |tau| = |ku u - be w| <= tau_max
        u = max((P.be*x(3) - P.tau_max)/P.ku, min((P.be*x(3) + P.tau_max)/P.ku, u));
        U(k) = u;
        x = Ad*x + Bd*u + Bp*perturbation((k-1)*h, P);
        X(k+1,:) = x';
        if abs(x(1)) > th_chute, fell = true; nf = k; break; end
    end
    R.t = (0:nf)'*P.Ts; R.x = X(1:nf+1,:); R.u = U(1:nf); R.fell = fell;
    R.wmax = max(abs(R.x(:,3)));
    i0 = find(sign(th0_deg)*R.x(:,1) <= 0, 1);
    if isempty(i0), R.t_cross = Inf; else, R.t_cross = R.t(i0); end
    tau = P.ku*R.u - P.be*R.x(1:end-1,3);
    R.taumax = min(max(abs(tau)), P.tau_max); R.taurms = sqrt(mean(tau.^2));
    R.ok = ~fell && abs(rad2deg(R.x(end,1))) < 0.5 && R.wmax < wsvc && abs(R.x(end,3)) < 1.0;
end


function a = angle_max(mw,P,wsvc,T_rise,rapide)
    % plus grand theta0 (deg) pour lequel la simulation reussit (bissection)
    ok = @(th) test_ok(mw,th,P,wsvc,T_rise,rapide);
    [~,~,~,~,kg] = plant(mw,P);
    lo = 0; hi = min(25, seuil_chute(P.tau_max,kg));   % au-dela de theta_chute : chute certaine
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
    S.th_c    = rad2deg(P.tau_max/(kg + 4*Jp/T^2));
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
    % Servo en prise directe sur l'axe de direction (N_dir = 1, pas de courroie)
    fprintf('\n=== Direction : servomoteur Futaba S-U400 en prise directe ===\n');
    D.tau_s = [98.6 109.7]*0.00706155;         % couple de calage a 6.6 V et 7.4 V : 0.696 / 0.775 N.m
    D.V     = [6.6 7.4];
    D.w_s   = (60*pi/180)/0.14;                % 0.14 s/60 deg a 6.6 V -> 7.48 rad/s
    M = T.M;  N_av = 0.4*M*P.g;                % 40 % du poids sur la roue avant
    mu = 0.7; r_eq = 0.05;                     % frottement de pivotement, bras equivalent conservatif
    T_br = mu*N_av*r_eq;                       % [N.m] (axe de direction vertical : pas de chasse)
    % couple gyroscopique de la roue avant : I_wf*(v/R_f)*phi_dot (axe de rotation propre latéral x vitesse de roulis)
    m_f = 0.30; R_f = T.Rw; I_wf = m_f*R_f^2;  % [A CONFIRMER : masse/inertie de la roue avant]
    phi_dot = 1.05;                            % vitesse de roulis max [rad/s] (simulation : ~1 rad/s)
    k_s = 2;                                   % coefficient de securite
    tau_g = k_s*I_wf*(T.v/R_f)*phi_dot;
    T_req = T_br + tau_g;                      % couple demande au servo (prise directe, pas de pertes de transmission)
    d_max = deg2rad(30); t_br = 0.5; w_dir = d_max/t_br;
    fprintf('T_pivotement = %.3f N.m ; couple gyroscopique (k_s = %d) = %.3f N.m ; total a la roue = %.3f N.m\n', T_br, k_s, tau_g, T_req);
    for i = 1:2
        fprintf('S-U400 a %.1f V : couple servo = %.3f N.m (%.0f %% du calage %.3f ; critere <= 70 %%) ; vitesse requise %.2f rad/s (max servo %.2f) -> %s\n', ...
            D.V(i), T_req, 100*T_req/D.tau_s(i), D.tau_s(i), w_dir, D.w_s, verdict(T_req<=0.7*D.tau_s(i) && w_dir<=D.w_s));
    end
    fprintf('Sans le couple gyroscopique (a l''arret) : %.3f N.m (%.0f %% du calage a 6.6 V)\n', T_br, 100*T_br/D.tau_s(1));
    fprintf('Alimentation du servo : 7.4 V conseille -> regulateur dedie (la batterie 4S fournit 14.8 V)\n');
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
