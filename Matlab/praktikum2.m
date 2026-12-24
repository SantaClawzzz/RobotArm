%Praktikum 2

robot = rigidBodyTree('DataFormat','row');

% Define link lengths
l1 = 0.1;
l2 = 0.1502;
l3 = 0.2415;
l4 = 0.150;
l5 = 0.150;
l6 = 0.1288;

T0 = [1 0 0 0
      0 1 0 0
      0 0 1 l1
      0 0 0 1];

T1 = [0 1 0 0
      0 0 1 0
      1 0 0 l2
      0 0 0 1];

T2 = [1 0 0 l3
      0 1 0 0
      0 0 1 0
      0 0 0 1];

T3 = [0 0 1 l4
      1 0 0 0
      0 1 0 0
      0 0 0 1];

T4 = [0 1 0 0
      0 0 1 0
      1 0 0 l5
      0 0 0 1];

T5 = [0 0 1 l6
      1 0 0 0
      0 1 0 0
      0 0 0 1];

%Base link--------------------------------
link0 = rigidBody("base_link");
base = rigidBodyJoint("base_joint","fixed");
link0.Joint = base;
addVisual(link0, 'Mesh', {'STL/Base.stl',[0.001 0.001 0.001]});
addBody(robot,link0,"base");

%Link 1-----------------------------------
link1 = rigidBody('link1');
joint1 = rigidBodyJoint('joint1', 'revolute');
joint1.JointAxis = [0 0 1];
joint1.PositionLimits = [-pi pi];
setFixedTransform (joint1,T0);

link1.Joint = joint1;
addVisual(link1, 'Mesh', {'STL/Link1.stl',[0.001 0.001 0.001]});
addBody(robot, link1, "base_link");


%Link 2-----------------------------------
link2 = rigidBody('link2');
joint2 = rigidBodyJoint('joint2', 'revolute');
joint2.JointAxis = [0 0 1];
joint2.PositionLimits = [deg2rad(-80) deg2rad(140)];
setFixedTransform (joint2, T1);
addVisual(link2, 'Mesh', {'STL/Link2.stl',[0.001 0.001 0.001]});
link2.Joint = joint2;
addBody(robot, link2, "link1");

%Link 3-----------------------------------
link3 = rigidBody('link3');
joint3 = rigidBodyJoint('joint3', 'revolute');
joint3.JointAxis = [0 0 1];
joint3.PositionLimits = [deg2rad(-80) deg2rad(140)];
setFixedTransform (joint3, T2);
addVisual(link3, 'Mesh', {'STL/Link3.stl',[0.001 0.001 0.001]});
link3.Joint = joint3;
addBody(robot, link3, "link2");

%Link 4-----------------------------------
link4 = rigidBody('link4');
joint4 = rigidBodyJoint('joint4', 'revolute');
joint4.JointAxis = [0 0 1];
joint4.PositionLimits = [-pi pi];
setFixedTransform (joint4, T3);
addVisual(link4, 'Mesh', {'STL/Link4.stl',[0.001 0.001 0.001]});
link4.Joint = joint4;
addBody(robot, link4, "link3");

%Link 5-----------------------------------
link5 = rigidBody('link5');
joint5 = rigidBodyJoint('joint5', 'revolute');
joint5.JointAxis = [0 0 1];
joint5.PositionLimits = [deg2rad(-95) deg2rad(95)];
setFixedTransform (joint5, T4);
addVisual(link5, 'Mesh', {'STL/Link5.stl',[0.001 0.001 0.001]});
link5.Joint = joint5;
addBody(robot, link5, "link4");

%LinkEE-----------------------------------
linkEE = rigidBody('linkEE');
jointEE = rigidBodyJoint('jointEE', 'revolute');
jointEE.JointAxis = [0 0 1];
jointEE.PositionLimits = [-pi pi];
setFixedTransform (jointEE, T5);
addVisual(linkEE, 'Mesh', {'STL/Link6.stl',[0.001 0.001 0.001]});
linkEE.Joint = jointEE;
addBody(robot, linkEE, 'link5');


%%----------------------------------------
% 3D elementaarpöörded
R_x = @(theta) [1 0 0;
                0 cos(theta) -sin(theta);
                0 sin(theta) cos(theta)];
R_y = @(theta) [cos(theta) 0 sin(theta);
                0 1 0; 
                -sin(theta) 0 cos(theta)];
R_z = @(theta) [cos(theta) -sin(theta) 0;
                sin(theta) cos(theta) 0 ;
                0 0 1];
R = @(alpha, beta, gamma) R_x(alpha) * R_y(beta) * R_z(gamma); % Ümber fikseeritud teljestiku

% Koordinaadistikud ---------------------------------------------

% {A}
T_sA = [1 0 0 0.4;
        0 -1 0 0.10;
        0 0 -1 0.10;
        0 0 0 1];

% {B}
T_sB = [0 -1 0 0.35;
        0  0 -1 -0.2;
        1  0 0 0.30
        0 0 0 1];

% {C}
R_C = R(pi,pi/4,pi/2);
p_C0 = [0.3;
       0.2
       0.1];

T_sC = [R_C p_C0;
        0 0 0 1];

% {D}
R_D = R(0,deg2rad(200),deg2rad(-20));
p_D0 = [0.37;
       -0.11
       0.20];

T_sD = [R_D p_D0;
        0 0 0 1];

%Pöördkinemaatika-------------------------------

ik = inverseKinematics("RigidBodyTree",robot);
weights = [1 1 1 1 1 1];
initialguess = homeConfiguration(robot);
eePoseTF = T_sD;
[config,solutionInfo] = ik("linkEE",eePoseTF,weights,initialguess);


%Lõpulüli linkEE teisendus baasteljestiku suhtes
tform_linkEE = getTransform(robot, config, "linkEE");
disp('linkEE teisendusmaatriks baasi suhtes:');
disp(tform_linkEE);

%Visu-------------------------------
showdetails(robot);
disp(config);
show(robot,config);


gui = interactiveRigidBodyTree(robot,MarkerScaleFactor=0.5); %Interaktiivne gui
axis ([-1 1 -1 1 -1 2]);
grid on;
hold on

plotFrame(T_sA, 'A', 0.10);
plotFrame(T_sB, 'B', 0.10);
plotFrame(T_sC, 'C', 0.10);
plotFrame(T_sD, 'D', 0.10);