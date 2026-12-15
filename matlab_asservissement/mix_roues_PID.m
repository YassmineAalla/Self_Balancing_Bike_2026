%% =====================================================================
%%  mix_pid.m - Gr5 - Moto a roue de reaction
%%  Toutes les figures du script PID (simulation_simple_PID_V1/V2.m) avec
%%  la roue simple (V1) et la roue cylindrique (V2) SUPERPOSEES sur chaque graphique.
%%  Convention pour toutes les figures : V1 = roue simple (736 g)      -> trait POINTILLE (--)
%%                                       V2 = roue cylindrique (608 g) -> trait PLEIN (-)
%%  La couleur donne la commande ou le cas ; le style donne la roue.
%%  Figures produites :
%%    mix_PID_essai_10deg.png         PID pur, depart a +/-10 deg (theta, w, u)
%%    mix_PID_essai_perturbation.png  PID pur et LQR, 3 poussees de 0,3 N.m (theta, w)
%%    mix_PID_cascade_vs_simple.png   PID cascade et PID pur : depart a 10 deg et 3 poussees
%%    mix_PID_cascade_vs_LQR.png      PID cascade et LQR, 3 poussees (theta, w, u)
%%  Aucune toolbox n'est necessaire (ni Simulink, ni Control System Toolbox) :
%%   - le PID pur des figures 1 et 2 est simule en temps continu (Runge-Kutta 4, pas de 0,1 ms),
%%     comme le bloc PID de Simulink (derivee filtree, saturation +/-12 V, anti-emballement par clamping) ;
%%   - le LQR et les deux PID des figures 3 et 4 sont simules dans la boucle discrete du
%%     calculateur (Ts = 1,5 ms), exactement comme dans simulation_simple_PID_V1/V2.m.
%% =====================================================================
clear; close all; clc
ici = fileparts(mfilename('fullpath')); if isempty(ici), ici = pwd; end
cd(ici);
for f = {'mix_PID_essai_10deg.png','mix_PID_essai_perturbation.png','mix_PID_cascade_vs_simple.png','mix_PID_cascade_vs_LQR.png'}
    if exist(fullfile(ici,f{1}),'file'), delete(fullfile(ici,f{1})); end
end

%% 1. Les deux roues (CAO SolidWorks) et le gain LQR de chaque roue (scripts V1 / V2)
%        nom,                           m_p,  l_cm,    J_O,        J_2,           Kr (LQR, regle de Bryson)
VERS = { 'V1 roue simple (736 g)',      2.60, 0.1049,  0.0416374,  0.00477681297, [191.56 28.416 0.6870] ; ...
         'V2 roue cylindrique (608 g)', 2.40, 0.10148, 0.03820593, 0.00500505521, [182.19 27.515 0.6850] };

%% 2. Moteur Pololu 37D 30:1 (12 V) et correcteurs (memes valeurs que les scripts V1 / V2)
MAX_V = 12; Ra = 12/5.5; tau_s = 14*0.0980665; Kt = tau_s/5.5; Kb = 12/(330*2*pi/60);
ku = Kt/Ra; be = Kt*Kb/Ra; wnl = 330*2*pi/60;
Kp = 80; Ki = 400; Kd = 3; N = 100;              % PID sur l'angle (PID pur et boucle interne du cascade)
Kpw = 0.003; Kiw = 0.001; th_ref_max = deg2rad(8); % boucle externe du PID cascade
Ts = 1.5e-3;                                       % periode d'echantillonnage [s]
theta0_deg = 10; pert_Nm = 0.3;                    % essais : depart a 10 deg ; 3 poussees de 0,3 N.m
st = {'--','-'}; lw = 1.5;                         % style : V1 pointille, V2 plein
cPID = [0.85 0.33 0.10]; cCAS = [0.00 0.45 0.74]; cLQR = [0.47 0.67 0.19];
cP10 = [0.00 0.45 0.74]; cM10 = [0.85 0.33 0.10];  % +10 deg bleu, -10 deg orange

%% 3. Simulations pour chaque roue
for v = 1:2
    Mg = VERS{v,2}*VERS{v,3}*9.81; J_2 = VERS{v,5}; J_p = VERS{v,4} - J_2; Kr = VERS{v,6};
    A  = [0 1 0; Mg/J_p 0 be/J_p; -Mg/J_p 0 -be*(1/J_2+1/J_p)];
    B  = [0; -ku/J_p; ku*(1/J_2+1/J_p)];
    Bp = [0; 1/J_p; -1/J_p];
    thc = rad2deg(asin(min(1, tau_s/Mg)));                    % seuil de chute [deg]
    % bornes de Routh du PID pur
    a3 = J_p*J_2; a2 = be*(J_p+J_2) + J_2*ku*Kd; a1 = J_2*(ku*Kp - Mg);
    Kp_min = Mg/ku; Ki_min = Mg*be/(J_2*ku); Ki_max = (a2*a1/a3 + Mg*be)/(J_2*ku);
    % poles du PID cascade (etats : theta, theta', w, int(e), filtre D, int(w))
    Ce = [1 0 Kpw 0 0 Kiw];
    Acas = zeros(6); Acas(1:3,1:3) = A; Acas(4,:) = Ce; Acas(5,:) = N*Ce; Acas(5,5) = -N; Acas(6,3) = 1;
    Kcas = (Kp+Kd*N)*Ce; Kcas(4) = Kcas(4) + Ki; Kcas(5) = Kcas(5) - Kd*N;
    p_cas = eig(Acas + [B;0;0;0]*Kcas);
    assert(all(real(p_cas) < 0), 'PID cascade instable.');
    fprintf('%-28s : Mg = %.4f N.m/rad ; J_p = %.4e ; J_2 = %.4e ; theta_chute = %.1f deg\n', VERS{v,1}, Mg, J_p, J_2, thc);
    fprintf('   Routh : Kp_min = %.1f ; Ki_min = %.0f ; Ki_max = %.0f | poles cascade : %s\n', Kp_min, Ki_min, Ki_max, mat2str(sort(p_cas).',3));
    % --- Figure 1 et 2 : PID pur en temps continu (equivalent du modele Simulink) ---
    D(v).p10 = pid_continu(A,B,Bp,[Kp Ki Kd N],MAX_V,[deg2rad( theta0_deg);0;0],0,8,thc);   %#ok<SAGROW>
    D(v).m10 = pid_continu(A,B,Bp,[Kp Ki Kd N],MAX_V,[deg2rad(-theta0_deg);0;0],0,8,thc);
    D(v).pq  = pid_continu(A,B,Bp,[Kp Ki Kd N],MAX_V,[0;0;0],pert_Nm,10,thc);
    % --- LQR discret, 3 poussees ---
    Md = expm([A B Bp; zeros(2,5)]*Ts); Ad = Md(1:3,1:3); Bd = Md(1:3,4); Bpd = Md(1:3,5);
    D(v).L = lqr_discret(Ad,Bd,Bpd,Kr,MAX_V,Ts,pert_Nm,10);
    % --- PID pur et PID cascade dans la boucle discrete (figures 3 et 4) ---
    for ic = 1:2
        for is = 1:2
            D(v).C(ic,is) = pid_discret(Ad,Bd,Bpd,ic==2,is,[Kp Ki Kd N],[Kpw Kiw th_ref_max],MAX_V,Ts,theta0_deg,pert_Nm,thc);
        end
    end
    D(v).thc = thc;
    fprintf('   PID pur (continu) 10 deg : w a 8 s = %.2f rad/s ; poussees : chute = %d (t = %.2f s), w final = %.1f rad/s\n', ...
        D(v).p10.w(end), D(v).pq.chute, D(v).pq.t(end), D(v).pq.w(end));
    fprintf('   LQR poussees : |theta|max = %.2f deg ; |w|max = %.1f ; |u|max = %.1f V\n', max(abs(D(v).L.th)), max(abs(D(v).L.w)), max(abs(D(v).L.u)));
    fprintf('   PID cascade poussees : |theta|max = %.2f deg ; |w|max = %.1f ; |u|max = %.1f V ; PID pur discret : chute = %d (t = %.2f s)\n', ...
        max(abs(D(v).C(2,2).th)), max(abs(D(v).C(2,2).w)), max(abs(D(v).C(2,2).u)), D(v).C(1,2).chute, D(v).C(1,2).t(end));
end
% Controle : les courbes V1 et V2 doivent etre differentes sur chaque figure
ec = @(a,b) max(abs(a(1:min(numel(a),numel(b))) - b(1:min(numel(a),numel(b)))));
E = [ec(D(1).p10.w,D(2).p10.w), ec(D(1).pq.w,D(2).pq.w), ec(D(1).L.w,D(2).L.w), ...
     ec(D(1).C(2,1).w,D(2).C(2,1).w), ec(D(1).C(2,2).w,D(2).C(2,2).w)];
fprintf('Ecarts V1 / V2 sur w : PID 10 deg %.2f ; PID poussees %.2f ; LQR poussees %.2f ; cascade 10 deg %.2f ; cascade poussees %.2f rad/s\n', E);
assert(all(E > 0.05), 'Courbes V1 et V2 identiques : verifier les parametres des roues.');

%% 4. Figure 1 : PID pur, depart a +/-10 deg
figure('Color','w','Position',[60 60 1000 700]);
etiq = {'\theta (deg)','vitesse roue relative w (rad/s)','tension u (V)'}; ch = {'th','w','u'};
for j = 1:3
    subplot(3,1,j); hold on; grid on; ylabel(etiq{j});
    for v = 1:2
        plot(D(v).p10.t, D(v).p10.(ch{j}), st{v}, 'Color', cP10, 'LineWidth', lw);
        plot(D(v).m10.t, D(v).m10.(ch{j}), st{v}, 'Color', cM10, 'LineWidth', lw);
    end
    xlim([0 8]);
end
xlabel('t (s)'); subplot(3,1,1); legend({'V1 +10 deg','V1 -10 deg','V2 +10 deg','V2 -10 deg'},'Location','northeast');
sgtitle('PID pur sur l''angle : V1 roue simple (--) / V2 roue cylindrique (-)');
exportgraphics(gcf,'mix_PID_essai_10deg.png','Resolution',200);

%% 5. Figure 2 : PID pur et LQR, 3 poussees
figure('Color','w','Position',[80 80 1000 560]);
for j = 1:2
    subplot(2,1,j); hold on; grid on;
    for v = 1:2
        if j == 1, yL = D(v).L.th; yP = D(v).pq.th; else, yL = D(v).L.w; yP = D(v).pq.w; end
        plot(D(v).L.t, yL, st{v}, 'Color', cLQR, 'LineWidth', lw);
        plot(D(v).pq.t, yP, st{v}, 'Color', cPID, 'LineWidth', lw);
        if D(v).pq.chute, plot(D(v).pq.t(end), yP(end), 'x', 'Color', cPID, 'MarkerSize', 10, 'LineWidth', 2, 'HandleVisibility','off'); end
    end
    xline([1 4 7],':','HandleVisibility','off'); xlim([0 10]);
    if j == 1
        for v = 1:2, yline(D(v).thc,['r' st{v}],'HandleVisibility','off'); yline(-D(v).thc,['r' st{v}],'HandleVisibility','off'); end
        ylabel('\theta (deg)'); legend({'V1 LQR','V1 PID pur','V2 LQR','V2 PID pur'},'Location','northwest');
    else
        yline(wnl,'k--','HandleVisibility','off'); yline(-wnl,'k--','HandleVisibility','off');
        ylabel('w (rad/s)'); xlabel('t (s)');
    end
end
sgtitle(sprintf('3 poussees de %.1f N.m (t = 1, 4, 7 s) : V1 roue simple (--) / V2 roue cylindrique (-) ; x = chute', pert_Nm));
exportgraphics(gcf,'mix_PID_essai_perturbation.png','Resolution',200);

%% 6. Figure 3 : PID cascade et PID pur (depart a 10 deg ; 3 poussees)
figure('Color','w','Position',[60 60 1250 700]);
titres = {sprintf('Depart a %d deg',theta0_deg), sprintf('3 poussees de %.1f N.m (t = 1, 4, 7 s)',pert_Nm)};
for is = 1:2
    subplot(2,2,is); hold on; grid on;
    for v = 1:2
        plot(D(v).C(1,is).t, D(v).C(1,is).th, st{v}, 'Color', cPID, 'LineWidth', lw);
        plot(D(v).C(2,is).t, D(v).C(2,is).th, st{v}, 'Color', cCAS, 'LineWidth', lw);
        plot(D(v).C(2,is).t, D(v).C(2,is).ref, st{v}, 'Color', [0.55 0.75 0.95], 'LineWidth', 0.8);
        if D(v).C(1,is).chute, plot(D(v).C(1,is).t(end), D(v).C(1,is).th(end), 'x', 'Color', cPID, 'MarkerSize', 10, 'LineWidth', 2, 'HandleVisibility','off'); end
    end
    ylabel('\theta (deg)'); title(titres{is}); xlim([0 10]);
    if is == 2, xline([1 4 7],':','HandleVisibility','off'); end
    if is == 1, legend({'V1 PID pur','V1 PID cascade','V1 \theta_{ref}','V2 PID pur','V2 PID cascade','V2 \theta_{ref}'},'Location','northeast'); end
    subplot(2,2,is+2); hold on; grid on;
    for v = 1:2
        plot(D(v).C(1,is).t, D(v).C(1,is).w, st{v}, 'Color', cPID, 'LineWidth', lw);
        plot(D(v).C(2,is).t, D(v).C(2,is).w, st{v}, 'Color', cCAS, 'LineWidth', lw);
    end
    yline(wnl,'k--','HandleVisibility','off'); yline(-wnl,'k--','HandleVisibility','off');
    ylabel('w (rad/s)'); xlabel('t (s)'); xlim([0 10]);
    if is == 2, xline([1 4 7],':','HandleVisibility','off'); end
end
sgtitle('PID cascade et PID pur : V1 roue simple (--) / V2 roue cylindrique (-) ; x = chute');
exportgraphics(gcf,'mix_PID_cascade_vs_simple.png','Resolution',200);

%% 7. Figure 4 : PID cascade et LQR, 3 poussees
figure('Color','w','Position',[80 80 1000 720]);
etiq = {'\theta (deg)','w (rad/s)','u (V)'}; ch = {'th','w','u'};
for j = 1:3
    subplot(3,1,j); hold on; grid on; ylabel(etiq{j});
    for v = 1:2
        plot(D(v).L.t, D(v).L.(ch{j}), st{v}, 'Color', cLQR, 'LineWidth', lw);
        plot(D(v).C(2,2).t, D(v).C(2,2).(ch{j}), st{v}, 'Color', cCAS, 'LineWidth', lw);
    end
    xline([1 4 7],':','HandleVisibility','off'); xlim([0 10]);
end
xlabel('t (s)'); subplot(3,1,1); legend({'V1 LQR','V1 PID cascade','V2 LQR','V2 PID cascade'},'Location','southeast');
sgtitle(sprintf('PID cascade et LQR, 3 poussees de %.1f N.m : V1 roue simple (--) / V2 roue cylindrique (-)', pert_Nm));
exportgraphics(gcf,'mix_PID_cascade_vs_LQR.png','Resolution',200);
fprintf('\nFigures ecrites : mix_PID_essai_10deg.png, mix_PID_essai_perturbation.png, mix_PID_cascade_vs_simple.png, mix_PID_cascade_vs_LQR.png\n');

%% ======================================================================
%% FONCTIONS LOCALES
%% ======================================================================
function p = poussee(t, pert_Nm)
    % couple de perturbation : 0,1 s a t = 1, 4 et 7 s
    p = pert_Nm*any(t >= [1 4 7] & t < [1 4 7] + 0.1);
end

function R = pid_continu(A,B,Bp,g,MAX_V,x0,pert_Nm,T,thc)
    % PID pur en temps continu, comme le bloc PID de Simulink :
    % u = Kp e + Ki int(e) + Kd N (e - xf), xf' = N (e - xf) (derivee filtree), e = theta - 0,
    % saturation +/-MAX_V, anti-emballement par clamping. Integration Runge-Kutta 4, pas de 0,1 ms.
    dt = 1e-4; n = round(T/dt); dec = 10;                  % une valeur gardee toutes les 1 ms
    z = [x0; 0; 0];                                        % [theta; theta'; w; int(e); xf]
    m = floor(n/dec) + 1; t = zeros(m,1); th = t; w = t; u = t; j = 0; chute = false;
    for k = 0:n
        tk = k*dt;
        [d1,uk] = derive(tk, z, A,B,Bp,g,MAX_V,pert_Nm);
        if mod(k,dec) == 0
            j = j + 1; t(j) = tk; th(j) = rad2deg(z(1)); w(j) = z(3); u(j) = uk;
            if abs(th(j)) > thc, chute = true; break; end       % moto au sol : on arrete
        end
        if k == n, break; end
        d2 = derive(tk+dt/2, z+dt/2*d1, A,B,Bp,g,MAX_V,pert_Nm);
        d3 = derive(tk+dt/2, z+dt/2*d2, A,B,Bp,g,MAX_V,pert_Nm);
        d4 = derive(tk+dt,   z+dt*d3,   A,B,Bp,g,MAX_V,pert_Nm);
        z = z + dt/6*(d1 + 2*d2 + 2*d3 + d4);
    end
    R.t = t(1:j); R.th = th(1:j); R.w = w(1:j); R.u = u(1:j); R.chute = chute;
end

function [dz,us] = derive(tt, zz, A,B,Bp,g,MAX_V,pert_Nm)
    % derivee de l'etat [theta; theta'; w; int(e); xf] pour le PID pur continu
    e = zz(1); v = g(1)*e + g(2)*zz(4) + g(3)*g(4)*(e - zz(5));
    us = max(-MAX_V, min(MAX_V, v));
    dIe = e; if v ~= us && sign(g(2)*e) == sign(v), dIe = 0; end   % anti-emballement (clamping)
    dz = [A*zz(1:3) + B*us + Bp*poussee(tt, pert_Nm); dIe; g(4)*(e - zz(5))];
end

function R = lqr_discret(Ad,Bd,Bpd,Kr,MAX_V,Ts,pert_Nm,T)
    % LQR dans la boucle discrete du calculateur (bloqueur d'ordre zero, saturation +/-12 V)
    t = (0:Ts:T)'; x = zeros(3,numel(t)); u = zeros(numel(t),1);
    for k = 1:numel(t)-1
        u(k) = max(-MAX_V, min(MAX_V, Kr*x(:,k)));
        x(:,k+1) = Ad*x(:,k) + Bd*u(k) + Bpd*poussee(t(k), pert_Nm);
    end
    u(end) = u(end-1);
    R.t = t; R.th = rad2deg(x(1,:)'); R.w = x(3,:)'; R.u = u;
end

function R = pid_discret(Ad,Bd,Bpd,cascade,scenario,g,gw,MAX_V,Ts,theta0_deg,pert_Nm,thc)
    % PID pur (cascade = false) ou PID cascade (cascade = true) dans la boucle discrete,
    % comme dans simulation_simple_PID_V1/V2.m. scenario 1 : depart a theta0_deg ; 2 : 3 poussees.
    tC = (0:Ts:10)'; nC = numel(tC); xC = zeros(3,nC); uC = zeros(nC,1); rC = zeros(nC,1);
    if scenario == 1, xC(:,1) = [deg2rad(theta0_deg);0;0]; Pk = 0; else, Pk = pert_Nm; end
    Ie = 0; Iw = 0; Df = 0; e_prec = xC(1,1); kfin = nC;
    for k = 1:nC-1
        w_k = xC(3,k);
        if cascade                                   % boucle externe PI sur la vitesse de roue
            Iw = Iw + Ts*w_k;
            r = -(gw(1)*w_k + gw(2)*Iw);
            rs = max(-gw(3), min(gw(3), r));
            if r ~= rs, Iw = Iw - Ts*w_k; end        % anti-emballement
        else
            rs = 0;                                  % PID pur : consigne theta = 0
        end
        e = xC(1,k) - rs;
        Df = (Df + g(4)*(e - e_prec))/(1 + g(4)*Ts); e_prec = e;   % derivee filtree
        Ie = Ie + Ts*e;
        vC = g(1)*e + g(2)*Ie + g(3)*Df; us = max(-MAX_V, min(MAX_V, vC));
        if vC ~= us, Ie = Ie - Ts*e; end             % anti-emballement
        uC(k) = us; rC(k) = rs;
        xC(:,k+1) = Ad*xC(:,k) + Bd*us + Bpd*poussee(tC(k), Pk);
        if abs(rad2deg(xC(1,k+1))) > thc, kfin = k+1; break; end   % moto au sol
    end
    uC(kfin) = uC(max(kfin-1,1)); rC(kfin) = rC(max(kfin-1,1));
    R.t = tC(1:kfin); R.th = rad2deg(xC(1,1:kfin))'; R.w = xC(3,1:kfin)';
    R.u = uC(1:kfin); R.ref = rad2deg(rC(1:kfin)); R.chute = kfin < nC;
end
