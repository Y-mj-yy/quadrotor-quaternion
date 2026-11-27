function u=rotor_model(rotorSpeed)
parameters;
T=zeros(4,1);
M=zeros(4,1);
for i=1:4
T(i)=cT*rotorSpeed(i)^2;
M(i)=cM*rotorSpeed(i)^2;
end
f=T(1)+T(2)+T(3)+T(4);
tau_x=d*(T(4)-T(2));
tau_y=d*(T(1)-T(3));
tau_z=M(1)-M(2)+M(3)-M(4);
u.f=f;
u.tau=[tau_x;tau_y;tau_z];
end
