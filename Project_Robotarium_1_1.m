%% Simulator Skeleton File - Project 1 

% This file provides the bare-bones requirements for interacting with the
% Robotarium.  Note that this code won't actually run.  You'll have to
% insert your own algorithm!  If you want to see some working code, check
% out the 'examples' folder.

close all

%% Get Robotarium object used to communicate with the robots/simulator
N = 1;
r = Robotarium('NumberOfRobots', N, 'ShowFigure', true);
data = [];

% Select the number of iterations for the experiment.
iterations = 3000; % Do not change

% Create a boundary barrier
uni_barrier_certificate = create_uni_barrier_certificate_with_boundary();

% Other important variables
target1 = [-0.5; 0; 0];
target2 = [0.5; 0; 0];
k = 1;


plot(target1(1),target1(2), '*','linewidth',1); 
plot(target2(1),target2(2), '*','linewidth',1); 
plot(0,0, '+','linewidth',1); 
%%%%%%%%%%%%%%%%%%%%%%%% Place Static Variables Here %%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%    
% var = 0;
  
    
    
%%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


% Iterate for the previously specified number of iterations
% for t = 1:iterations
%     
%     % Retrieve the most recent poses from the Robotarium.  The time delay is
%     % approximately 0.033 seconds
%     p = r.get_poses();
% 
%     %%%%%%%%%%%%%%%%%%%%%%%% Place Algorithm Here %%%%%%%%%%%%%%%%%%%%%%%%%
%     %%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%
%     % u = ???;
%     
%     % You can try with u = [0.1; 0] and [0; 1] first. Observe what happens to
%     % get a sense of how it works.
%     
%     % You should think about implementing a finite-state machine. How many
%     % states are there? What are the transitions? What signals the transition
%     % from one state to another?
%     
%     
%     
%     
%     
%     
%     
%     
%     %%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%
%     %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%     
%     %% Send velocities to agents
%     
%     % Apply the barrier to the valocities
%     u = uni_barrier_certificate(u, p);
%     
%     % Set velocities of agents 1,...,N
%     r.set_velocities(1:N, u); % u is the input, a 2x1 vector for 1 robot 
%     
%     % Send the previously set velocities to the agents.  This function must be called!
%     data = [data [p; u]];
%     r.step(); 
% end

position_error = 0.01;
rotation_error = 0.01;
%=================================================================================%
%open loop inizio
%step 1: rotate direction towards target1
while true
p = r.get_poses();
phi = atan2((target1(2) -p(2,1)),(target1(1)-p(1,1)));
alpha = abs(phi - p(3,1));
w = 0.2; %rotate : angular velocity
u = [0; w];
u = uni_barrier_certificate(u, target1);
r.set_velocities(1, u);
data = [data [p(:,1); u]];
r.step();
if alpha < rotation_error
    break;
end
end 

%step 2: Go head to target1 from initial pose 
while true
p = r.get_poses();
dist_v = target1(1:2)-p(1:2,1);
v = 0.08; %go: linear velocity
u = [v; 0];
u = uni_barrier_certificate(u, target1);
r.set_velocities(1, u);
data = [data [p(:,1); u]];
r.step();
if norm(dist_v) < position_error
    break;
end
end

%step 3: rotate the direction towards target2 
while true
p = r.get_poses();
phi = atan2((target2(2) -p(2,1)),(target2(1)-p(1,1)));
alpha = abs(phi - p(3,1));
w = 0.2; %rotate : angular velocity
u = [0; w];
u = uni_barrier_certificate(u, target2);
r.set_velocities(1, u);
data = [data [p(:,1); u]];
r.step();
if alpha < rotation_error
    break;
end
end 


%step 4: Go head to target2 from target1
count = 0;
while true
p = r.get_poses();
dist_v = target2(1:2)-target1(1:2);
v = 0.08; %go: linear velocity
time_o = norm(dist_v)/v ;
num_iteration = ceil(time_o/0.033);%floor or ceil
u = [v; 0];
u = uni_barrier_certificate(u, target2);
r.set_velocities(1, u);
data = [data [p(:,1); u]];
r.step();
count = count+1;
if count >= num_iteration
    count = 0;
    break;
end
end

%step 5: rotate direction towards target1 again
while true
p = r.get_poses();
phi = atan2((target1(2) -p(2,1)),(target1(1)-p(1,1)));
alpha = abs(phi - p(3,1));
w = 0.2; %rotate : angular velocity
u = [0; w];
u = uni_barrier_certificate(u, target1);
r.set_velocities(1, u);
data = [data [p(:,1); u]];
r.step();
if alpha < rotation_error
    break;
end
end 
%step 6: Go head to target 2 from target 1
count = 0;
while true
p = r.get_poses();
dist_v = target2(1:2)-target1(1:2);
v = 0.08; %go: linear velocity
time_o = norm(dist_v)/v ;
num_iter = ceil(time_o/0.033);%floor or ceil
u = [v; 0];
u = uni_barrier_certificate(u, target2);
r.set_velocities(1, u);
data = [data [p(:,1); u]];
r.step();
count = count+1;
if count >= num_iter
    count = 0;
    break;
end
end
%open loop finito
%===============================================================================================%


%===============================================================================================%
%closed loop inizio
%Go to target 2 from target 1

while true
    p = r.get_poses();
dist_v= target2(1:2)-p(1:2,1);
phi = atan2(dist_v(2),dist_v(1));
w = k*(phi-p(3));
v = 0.08;
u = [v; w];
u = uni_barrier_certificate(u, target2);
r.set_velocities(1, u);
data = [data [p(:,1); u]];
r.step();
if norm(dist_v) <= position_error
    break;
end
end

%Go to target 1 from target 2
while true
p = r.get_poses();
dist_v= target1(1:2)-p(1:2,1);
phi = atan2(dist_v(2),dist_v(1));
w = k*(p(3)-phi);
v = 0.08;
u = [v; w];
u = uni_barrier_certificate(u, target1);
r.set_velocities(1, u);
data = [data [p(:,1); u]];
r.step();
if norm(dist_v) <= position_error
    break;
end
end

%closed loop finito
%===============================================================================================%

% %step 5:from target 2 to target 1 (Reverse Gear: Fun part)
% gamma = 3;
% k = 1;
% h = 0.05;
% position_error = 0.01;
% rotation_error = 0.05;
% while true
% p = r.get_poses();
% phi = atan2((target1(2) -p(2,1)),(target1(1)-p(1,1)))-target1(3);
% alpha = phi+(target1(3)-p(3,1));
% E = norm(p(1:2,1) - target1(1:2));
% v = gamma*cos(alpha)*E;%linear veloctiy calculation
% %phi = atan2((target1(2) -p(2,1)),(target1(1)-p(1,1)))-target1(3);
% %alpha = phi+(target1(3)-p(3,1));
% w = alpha + gamma*((cos(alpha)*sin(alpha))/alpha)*(alpha+h*phi);%Angular veloctiy calculation
% u = [v; w];
% u = uni_barrier_certificate(u, target1);
% r.set_velocities(1, u);
% data = [data [p(:,1); u]];
% r.step();
% if((norm(p(1:2,1) - target1(1:2))<= position_error))
%     break;
% end
% 
% end
% 
%step 5:from target 2 to target 1 (Reverse Gear: Fun part)
% gamma = 3;
% k = 1;
% h = 0.05;
% position_error = 0.01;
% rotation_error = 0.05;
% while true
% p = r.get_poses();
% phi = atan2((target2(2) -p(2,1)),(target2(1)-p(1,1)))-target2(3);
% alpha = phi+(target2(3)-p(3,1));
% E = norm(p(1:2,1) - target2(1:2));
% v = gamma*cos(alpha)*E;%linear veloctiy calculation
% %phi = atan2((target1(2) -p(2,1)),(target1(1)-p(1,1)))-target1(3);
% %alpha = phi+(target1(3)-p(3,1));
% w = alpha + gamma*((cos(alpha)*sin(alpha))/alpha)*(alpha+h*phi);%Angular veloctiy calculation
% u = [v; w];
% u = uni_barrier_certificate(u, target2);
% r.set_velocities(1, u);
% data = [data [p(:,1); u]];
% r.step();
% if((norm(p(1:2,1) - target2(1:2))<= position_error))
%     break;
% end
% 
% end


% Call r.debug() after our experiment is over!
save('data.mat', 'data');
r.debug(); % Do not modify


%%%%%%%%%%%%%%%%%%%%%%%% Place Helper Functions Here %%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%

% function a = foo(b)

  
    
    
%%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%