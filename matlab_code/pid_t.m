clear

f_sensor = 0;
f_ref = 5;
f_ref0 = 0 : (5/1000) : 5;
dz = 0;
T = 0.001;  % s
ke = 1.1e5;  % N/m

kp = 1e-6;
ki = 2e-7;
kd = 0;
e1 = 0;
e0 = 0;
ferr_last = 0;
ferr_acc = 0;
ferr_acc_max = 500;


dz_list = zeros(3000,1);
f_ref_list = zeros(3000,1) + 5;
f_ref_list(1:length(f_ref0)) = f_ref0; 
n_length = length(dz_list);
f_sensor_list = zeros(n_length,1);


de_max = 5e-6;  % 单位m
dz_max = 50000;  % 单位um
noise_list =  0.01 * randn(n_length,1);
for i = 1 : n_length
    if(dz < 0)
        f_sensor_list(i) = - ke * e0 + noise_list(i);
    else
        f_sensor_list(i) = noise_list(i);
    end
    f_err = f_sensor_list(i) - f_ref_list(i);

    e0 = kp*f_err + ki*ferr_acc + kd*(f_err-ferr_last);
    if(abs(e0-e1) > de_max)
        e0 = e1 + de_max * sign(e0-e1);
    end

    dz = e0*1000000;
    if abs(dz) > dz_max
        dz = dz/abs(dz)*dz_max;
    end

    ferr_acc = ferr_acc + f_err;
    if abs(ferr_acc) > ferr_acc_max
        if ferr_acc > 0
            ferr_acc = ferr_acc_max;
        else
            ferr_acc = -ferr_acc_max;
        end
    end
    ferr_last = f_err;
    e1 = e0;
    dz_list(i) = dz;

end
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