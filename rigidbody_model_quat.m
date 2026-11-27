clear;
clc;
parameters;
%% casename可以输入case_input的所有例子
caseName='定点悬停';

x0=zeros(13,1);
x0(1:3)=[0;0;-2];
x0(4:6)=[0;0;0];
x0(7:10)=[1;0;0;0];
x0(11:13)=[0;0;0];

[sigma,x0]=case_input_quat(caseName,x0);%油门，新加的内容
rotorSpeed=throttle_to_speed(sigma);
u=rotor_model(rotorSpeed);

tspan=0:0.02:5;
rhs=@(currentTime,currentState) rigidbody_equations_quat(currentState,u);
[outputTime,stateHistory]=ode45(rhs,tspan,x0);

nStep=size(stateHistory,1);%四元数转回欧拉角以便出图
eulerHistory=zeros(nStep,3);
for k=1:nStep
eulerAngle=quat2euler(stateHistory(k,7:10));
eulerHistory(k,:)=eulerAngle';
end
%% 画图
figure;
subplot(2,2,1);
plot(outputTime,stateHistory(:,1:3));
xlabel('时间 / s');
ylabel('位置 / m');
legend('x_e','y_e','z_e');
grid on;
subplot(2,2,2);
plot(outputTime,stateHistory(:,4:6));
xlabel('时间 / s');
ylabel('速度 / (m/s)');
legend('v_x','v_y','v_z');
grid on;
subplot(2,2,3);
plot(outputTime,eulerHistory*180/pi);
xlabel('时间 / s');
ylabel('欧拉角（由四元数换算）/ 度');
legend('phi','theta','psi');
grid on;
subplot(2,2,4);
plot(outputTime,stateHistory(:,11:13));
xlabel('时间 / s');
ylabel('机体系角速度 / (rad/s)');
legend('p','q','r');
grid on;
%% rigidbody_equations_quat
function dx=rigidbody_equations_quat(x,u)
parameters;
v=x(4:6);
q=x(7:10);
omega=x(11:13);
q=q/norm(q);
f=u.f;
tau=u.tau;
R=quat2rot(q);
Ga=zeros(3,1);
position_dot=v;
e3=[0;0;1];
v_b=R'*v;
drag_b=[-k_drag*v_b(1);-k_drag*v_b(2);0];%空气阻力
drag_e=R*drag_b;
velocity_dot=g*e3-(f/m)*R*e3+drag_e/m;
q0=q(1);
q1=q(2);
q2=q(3);
q3=q(4);
q_dot=0.5*[-q1,-q2,-q3;q0,-q3,q2;q3,q0,-q1;-q2,q1,q0]*omega;
omega_dot=J\(-cross(omega,J*omega)+Ga+tau);
dx=[position_dot;velocity_dot;q_dot;omega_dot];
end
