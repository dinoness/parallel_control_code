f_sensor = 0;
f_ref = 5;
f_ref0 = 0 : 1000 : 5;
dz_sum = 0;
dz = 0;
f_err = f_sensor - f_ref;
e2 = 0;
e1 = 0;
e0 = 0;
T = 0.001;  % s
ke = 1.1e5;  % N/m


omega_n = 20;
zeta = 0.8;
k = 5500;
m = (k+ke) / omega_n^2;
b = 2*zeta*((k+ke)*m)^0.5;



dz_list = zeros(3000,1);
dz_sum_list = zeros(3000,1);
f_ref_list = zeros(3000,1) + 5;
f_ref_list(1:length(f_ref0)) = f_ref0; 
n_length = length(dz_list);
f_sensor_list = zeros(n_length,1);


de_max = 5e-6;  % 单位m
dz_max = 50000;  % 单位um
noise_list =  0.1 * randn(n_length,1);
for i = 1 : n_length
    if(dz < 0)
        f_sensor_list(i) = - ke * e0 + noise_list(i);
    else
        f_sensor_list(i) = noise_list(i);
    end
    f_err = f_sensor_list(i) - f_ref_list(i);

    e0 = (T^2 * f_err + (T*b + 2*m) * e1 - m * e2) / (m + T*b + T^2 * k);
    if(abs(e0-e1) > de_max)
        e0 = e1 + de_max * sign(e0-e1);
    end

    dz = e0*1000000;
    if abs(dz) > dz_max
        dz = dz/abs(dz)*dz_max;
    end

    e2 = e1;
    e1 = e0;
    dz_list(i) = dz;

end
fprintf("m=%f,b=%f,k=%f\n",m,b,k)
figure(1)
set(gcf,'color','w');  % 底纹设置为白色
plot(dz_list)
ylabel("dz(um)")

figure(2)
set(gcf,'color','w');  % 底纹设置为白色
plot(f_sensor_list)
hold on
plot(f_ref_list)
ylabel("F(N)")




