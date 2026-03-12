%PARAMETROS
L = 2e-3;  
R = 10;    
C = 10e-6; 
Uin = 32;    
f_sw = 100e3;
duty = 0.40; 


tspan = [0 0.01];
x0 = [0; 0];     


buck_ode = @(t, x) buck_dynamics(t, x, L, R, C, Uin, f_sw, duty);

ajuste= odeset('MaxStep',1e-6);
[t, x] = ode45(buck_ode, tspan, x0, ajuste);


figure('Name', 'Simulación Convertidor CD-CD');
subplot(2,1,1);
plot(t, x(:,1), 'LineWidth', 1.2);
title('Corriente en el Inductor i_L(t)');
ylabel('Corriente (A)'); grid on;

subplot(2,1,2);
plot(t, x(:,2), 'r', 'LineWidth', 1.2);
title('Voltaje en el Capacitor V_c(t)');
ylabel('Voltaje (V)'); xlabel('Tiempo (s)'); grid on;


function dxdt = buck_dynamics(t, x, L, R, C, Uin, f_sw, duty)
    iL = x(1);
    Vc = x(2);
    
    dt = (mod(t, 1/f_sw) < (duty/f_sw)); 
     
    diL = (-1/L)*Vc + (Uin/L)*dt;
    dVc = (1/C)*iL - (1/(R*C))*Vc;
    
    if (iL <= 0 && diL < 0)
        diL = 0;
    end
    
    dxdt = [diL; dVc];
end