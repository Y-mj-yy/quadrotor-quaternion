function [sigma,x0]=case_input_quat(caseName,x0)
parameters;
tilt=15*pi/180;
phi=0;
theta=0;
verticalThrust=m*g;
yawThrust=0;

switch caseName
case '定点悬停'
verticalThrust=m*g;
case '原地偏航'
yawThrust=0.08;
case '向前飞'
theta=-tilt;
case '向后飞'
theta=tilt;
case '向左飞'
phi=-tilt;
case '向右飞'
phi=tilt;
case '斜向飞行'
phi=tilt;
theta=-tilt;
case '向上飞'
verticalThrust=1.1*m*g;
case '向下飞'
verticalThrust=0.9*m*g;
otherwise
error('未知工况');
end

x0(7:10)=euler2quat([phi;theta;0]);
f=verticalThrust/(cos(phi)*cos(theta));
singleThrust=f/4;
w13=sqrt((singleThrust+yawThrust)/cT);
w24=sqrt((singleThrust-yawThrust)/cT);
sigma=([w13;w24;w13;w24]-omega_b)/C_R;

end
