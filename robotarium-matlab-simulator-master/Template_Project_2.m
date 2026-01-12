%% Simulator Skeleton File - Project 2 

% This file provides the bare-bones requirements for interacting with the
% Robotarium.  Note that this code won't actually run.  You'll have to
% insert your own algorithm!  If you want to see some working code, check
% out the 'examples' folder.

close all

%% Get Robotarium object used to communicate with the robots/simulator
N = 3;
r = Robotarium('NumberOfRobots', N, 'ShowFigure', true, 'InitialConditions', [.5 0 .1;.1 .3 -.3;pi/2 pi-0.2 pi-0.1]);
data = [];

% Select the number of iterations for the experiment.
iterations = 1750; % Do not change 1750

% Other important variables
initpos1 = [.5; .1; pi/2];
initpos2 = [0; .3; pi-0.2];
initpos3 = [.1; -.3; pi-0.1];
target = [.3 .2 .1; 0 0 0];
targetalt = [.3 .1 .2; 0 0 0];


%%%%%%%%%%%%%%%%%%%%%%%% Place Static Variables Here %%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%    
% var = 0;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
targete1 = [0.4; .2; -pi/2];
targete2 = [0; .2; 0];
targete3 = [-0.2; .2; 0];
targete4 = [-0.2; 0; 0];
targete5 = [0.3; 0; 0];


target2 = [0.3; .3; 0];
target3 = [-0.3; 0.35; 0];
target3e = [-0.5; 0.35; 0];
target3e1 = [-0.6; -0.3; 0];

target42 = [0.5; -0.2; 0];
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% 
target5 = [-0.3; 0.3; 0];
target6 = [-0.6; -0.15; 0];
target7 = 0;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% 
target8 = [-0.3; 0; 0];
%target9 = [-0.3; 0; 0];
%target9 = [-0.4,0, 0]
target9 = [-0.4, -0.3,0];
target9e = [-0.5, -0.3,0];
target10 =0;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% 
target11 =[-0.2; 0; 0];
target12 = [-0.35; -0.3; 0];
target13 = 0;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% 
target14 = [0.3; 0; 0];
target15 = [-0.5; 0; 0];
target3d = [-0.5; 0; 0];
target3de = [-0.3; 0; 0];

target15e = [0.2; 0; 0];
target15f = [0.1; 0; 0];

target_e = [-0.25; 0.2; 0];

target4 = [0.5; -0.3; 0];
target41 = [-0.1, -0.3, pi];
target42 = [-0.2, -0.2, pi];
target43 = [0.3, -0.15, +0.1];
target44 = [-0.4, -0.2, 0];

target90 = [0,-0.2, 0];
target91 = [-0.1,-0.2, 0];
target92 = [0.1,-0.15, 0];
target93 = [0.45,-0.15, 0];
target94 = [0,-0.3, 0];
target95 = [-0.3,-0.3, 0];
target96 = [-0.3,0, 0];
 
flag_1 = 0;
flag_2 = 0;
flag_3 = 0;
w_max = pi/4;
    
    
%%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


% Iterate for the previously specified number of iterations
for t = 1:iterations
    
    % Retrieve the most recent poses from the Robotarium.  The time delay is
    % approximately 0.033 seconds
    p = r.get_poses();
    
    % Plot the traces every 20 iterations
    if mod(t,20) == 0
        plot(p(1,1),p(2,1),'k.',p(1,2),p(2,2),'m.',p(1,3),p(2,3),'b.');
    end
    
    % Success check with position tolerance embedded
    if isequal(round(p(1:2,:), 2), target) || isequal(round(p(1:2,:), 2), targetalt)
        fprintf('Success! The final iteration number is %d.\n', t);
        break
    end
    
    %%%%%%%%%%%%%%%%%%%%%%%% Place Algorithm Here %%%%%%%%%%%%%%%%%%%%%%%%%
    %%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%
    % u = ???;
    
    % You can try with u = [0.03 0.02 0.01; 0 0 0] first. Observe what happens to
    % get a sense of how it works.
    
    
    

    if flag_1 == 0
        [v1,flag_1] = pose_vel(p(1:3,1), targete1, flag_1,9);
    elseif flag_1 == 1
        [v1,flag_1] = pose_vel(p(1:3,1), targete2, flag_1,8);
    elseif flag_1 == 2
        [v1,flag_1] = pose_vel(p(1:3,1), targete3, flag_1,7);
    elseif flag_1 == 3
        [v1,flag_1] = pose_vel(p(1:3,1), targete4, flag_1,14);
    elseif flag_1 == 4
        [v1,flag_1] = pose_vel(p(1:3,1), targete5, flag_1,15);
    end    
    
    if flag_2 == 0
         [v2,flag_2] = pose_vel(p(1:3,2), target3e, flag_2,21);
    elseif flag_2 == 1
        [v2,flag_2] = pose_vel(p(1:3,2), target3e1, flag_2,22);
    elseif flag_2 == 2
        [v2,flag_2] = pose_vel(p(1:3,2), target3de, flag_2,24);
    elseif flag_2 == 3
        [v2,flag_2] = pose_vel(p(1:3,2), target11, flag_2,25);
    elseif flag_2 == 4
        [v2,flag_2] = pose_vel(p(1:3,2), target15e, flag_2,48);
    end 

    
     if flag_3 == 0
         [v3,flag_3] = pose_vel(p(1:3,3), target91, flag_3,91);
     elseif flag_3 == 1
        [v3,flag_3] = pose_vel(p(1:3,3), target92, flag_3,92);
     elseif flag_3 == 2
        [v3,flag_3] = pose_vel(p(1:3,3), target93, flag_3,93);
     elseif flag_3 == 3
        [v3,flag_3] = pose_vel(p(1:3,3), target94, flag_3,94);
     elseif flag_3 == 4
        [v3,flag_3] = pose_vel(p(1:3,3), target95, flag_3,95);
     elseif flag_3 == 5
        [v3,flag_3] = pose_vel(p(1:3,3), target96, flag_3,96);
     elseif flag_3 == 6
        [v3,flag_3] = pose_vel(p(1:3,3), target11, flag_3,97);
    elseif flag_3 == 7
        [v3,flag_3] = pose_vel(p(1:3,3), target15f, flag_3,98);
    end 

    u = [v1(1) v2(1) v3(1); v1(2) v2(2) v3(2) ];
    %%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    
    %% Send velocities to agents
    % Set velocities of agents 1,...,N
    r.set_velocities(1:N, u); % u is the input, a 2x3 vector for 3 robots 
    
    % Send the previously set velocities to the agents.  This function must be called!
    data = [data [p(:, 1); u(:, 1); p(:, 2); u(:, 2); p(:, 3); u(:, 3)]];
    r.step(); 
end
    
% Call r.debug() after our experiment is over!
save('data.mat', 'data');
r.debug(); % Do not modify


%%%%%%%%%%%%%%%%%%%%%%%% Place Helper Functions Here %%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%

% function a = foo(b)
        
%closed loop form to go to target_pose from initial pose 
function [u,flag] = pose_vel(initial_pose, target_pose, flag,direc)
dist_v = target_pose(1:2)-initial_pose(1:2);
phi = atan2(dist_v(2),dist_v(1));
%phi = cos2(dist_v(2),dist_v(1));
k = 1;
w_max = pi/4;
if direc == 48
    w = 0.5*(phi-initial_pose(3));
    if w >= pi/2
        w = pi/2;
    elseif w<= -pi/2
        w = -pi/2;
    end
    position_error = 0.01;
    v = 0.02; %go: linear velocity
end
if direc == 98
    w = 0.5*(phi-initial_pose(3));
    if w >= pi/2
        w = pi/2;
    elseif w<= -pi/2
        w = -pi/2;
    end
    position_error = 0.01;
    v = 0.02; %go: linear velocity
end
if direc == 97
    %true w = 0.5*(phi-initial_pose(3));
    w = 1*(phi-initial_pose(3));
    if w >= pi/6
        w = pi/6;
    elseif w<= -pi/6
        w = -pi/6;
    end
    position_error = 0.01;
    v = 0.037; %go: linear velocity
end
if direc == 96
	w = -0.1346*(initial_pose(3)-phi);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.305;
    v = 0.0504; %go: linear velocity
end
if direc == 95
	w = 0.2*(initial_pose(3)-phi);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.06; %go: linear velocity
end
if direc == 94
    w = -(0.1*phi-initial_pose(3));
    
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.4;
    v = 0.06; %go: linear velocity
end
if direc == 93
	w = (0.004*phi-initial_pose(3));
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.6001;
    v = 0.04; %go: linear velocity
end
if direc == 92
	w = (initial_pose(3)-pi*phi);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.255;
    v = 0.04; %go: linear velocity
end
if direc == 91
	w = (initial_pose(3)-pi*phi);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.236;
    v = 0.08; %go: linear velocity
end
if direc == 90
	w = -2*(initial_pose(3)-phi);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.208;
    v = 0.078; %go: linear velocity
end
if direc == 2
	w = 0.2*(initial_pose(3)-phi);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.08; %go: linear velocity
end
if direc == 62
	w = -2*(initial_pose(3)-phi);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.8;
    v = 0.03; %go: linear velocity
end
if direc == 61
	w = -2*(initial_pose(3)-phi);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.244;
    v = 0.05; %go: linear velocity
end
if direc == 60
    w = 2*(phi-initial_pose(3));
    
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.03; %go: linear velocity
end
if direc == 59
    w = 2*(phi-initial_pose(3));
    
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.153;
    v = 0.055; %go: linear velocity
end
if direc == 58
	w = 0;
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.27;
    v = 0.08; %go: linear velocity
end
if direc == 1
    w = k*(phi-initial_pose(3));
    
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.08; %go: linear velocity
end
if direc == 57
	w = 0.0095*(phi-initial_pose(3));
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.11;
    v = 0.08; %go: linear velocity
end
if direc == 73
     if phi > pi
        phi = phi - 2*pi;
    elseif phi < -pi
        phi = phi + 2*pi;
    end
    w = k*(phi-initial_pose(3));
    
    
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.08; %go: linear velocity
end
if direc == 72
     if phi > pi
        phi = phi - 2*pi;
    elseif phi < -pi
        phi = phi + 2*pi;
    end
	w = 1*(initial_pose(3)-phi);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.5;
    v = 0.06; %go: linear velocity
end
if direc == 71
    w = 0.3*(phi-initial_pose(3));
    
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.07; %go: linear velocity
end
if direc == 41
    w = 0.2*(phi-initial_pose(3));
    
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.08; %go: linear velocity
end
if direc == 29
    w = 1.5*(phi-initial_pose(3));
    
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.06; %go: linear velocity
end
if direc == 7
    w = k*(phi-initial_pose(3));
    
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.005;
    v = 0.08; %go: linear velocity
end
if direc == 8
	w = 1*(initial_pose(3)-phi);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.06;
    v = 0.08; %go: linear velocity
end
if direc == 9
	w = 0.7*(phi-initial_pose(3));
    %w = minmax(w,-w_max,w_max);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.04;
    v = 0.06; %go: linear velocity
end
if direc == 11
	w = 1*(phi-initial_pose(3));
    %w = minmax(w,-w_max,w_max);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.08; %go: linear velocity
end
if direc == 12
	w = 0.2*(initial_pose(3)-phi);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.02;
    v = 0.08; %go: linear velocity
end
if direc == 13
    w = 1.6*(phi-initial_pose(3));
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
%     disp("thttha")
%     disp(w)
    position_error = 0.01;
    v = 0.08; %go: linear velocity
end
if direc == 14
    %true w = 0.5*(phi-initial_pose(3));
    w = 1*(phi-initial_pose(3));
    if w >= pi/6
        w = pi/6;
    elseif w<= -pi/6
        w = -pi/6;
    end
    position_error = 0.02;
    v = 0.04; %go: linear velocity
end
if direc == 15
    w = 0.5*(phi-initial_pose(3));
    if w >= pi/2
        w = pi/2;
    elseif w<= -pi/2
        w = -pi/2;
    end
    position_error = 0.01;
    v = 0.02; %go: linear velocity
end
if direc == 21
	w = 0.2*(initial_pose(3)-phi);
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.07; %go: linear velocity
end

if direc == 22
    w = 1*(phi-initial_pose(3));
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.06; %go: linear velocity
end

if direc == 23
    w = 1*(phi-initial_pose(3));
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.25;
    v = 0.06; %go: linear velocity
end
if direc == 24
    w = 1*(phi-initial_pose(3));
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.07; %go: linear velocity
end
if direc == 25
    %true w = 0.5*(phi-initial_pose(3));
    w = 1*(phi-initial_pose(3));
    if w >= pi/6
        w = w_max;
    elseif w<= -pi/6
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.04; %go: linear velocity
end

if direc == 10
	w = 1.2*(initial_pose(3)-phi);
    
    if w >= w_max
        w = w_max;
    elseif w<= -w_max
        w = -w_max;
    end
    position_error = 0.01;
    v = 0.06; %go: linear velocity
end

if (norm(dist_v) <= position_error) 
	u = [0;0];
	flag = flag+1;
    
    %pause(0.1)
else	
	u = [v;w];
end 
end
%%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


