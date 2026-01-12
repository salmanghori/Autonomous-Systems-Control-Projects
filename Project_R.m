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

% plot(target1(1),target1(2), '*','linewidth',1); 
% plot(target2(1),target2(2), '*','linewidth',1); 
% plot(0,0, '+','linewidth',1); 
%%%%%%%%%%%%%%%%%%%%%%%% Place Static Variables Here %%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%    
% var = 0;
  
n =0;    
flag = 0;
count =0; 
position_error = 0.05;
rotation_error = 0.02;

%%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


% Iterate for the previously specified number of iterations
for t = 1:iterations
    
    % Retrieve the most recent poses from the Robotarium.  The time delay is
    % approximately 0.033 seconds
    p = r.get_poses();

    %%%%%%%%%%%%%%%%%%%%%%%% Place Algorithm Here %%%%%%%%%%%%%%%%%%%%%%%%%
    %%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%
    % u = ???;
    
    % You can try with u = [0.1; 0] and [0; 1] first. Observe what happens to
    % get a sense of how it works.
    
    % You should think about implementing a finite-state machine. How many
    % states are there? What are the transitions? What signals the transition
    % from one state to another?


    
switch flag
    %open loop inizio
    case 0
	%step 0: direction rotate towards target1
        [u,flag] = rotate(p, target1, flag);
    case 1
	%step 1: Go head to target1 from initial pose
        [u,flag] = gohead(p, target1, flag);
    case 2
	%step 2: direction rotate towards target2
        [u,flag] = rotate(p, target2, flag);
    case 3
	%step 3: (Iterative way) : Go head to target2 from target1 
		[u,flag,count] = gohead_iterative(target1, target2, flag, count);
	case 4
	%step 4: direction rotate towards target1
        [u,flag] = rotate(p, target1, flag);
	case 5
	%step 5: Go head to target1 from target2
        [u,flag,count] = gohead_iterative(target2, target1, flag, count);
	%open loop finito
	%closed loop inizio
	case 6
	%step 6: from target1 to target2  
	    [u,flag] = pose_vel(p, target2, flag,1);
	case 7
	%step 7: from target2 to target1
	    [u,flag] = pose_vel(p, target1, flag,0);
	%closed loop finito	
    otherwise
        break;
end
    
    
    
    
    
    
    %%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    
    %% Send velocities to agents
    
    % Apply the barrier to the valocities
    u = uni_barrier_certificate(u, p);
    
    % Set velocities of agents 1,...,N
    r.set_velocities(1:N, u); % u is the input, a 2x1 vector for 1 robot 
    
    % Send the previously set velocities to the agents.  This function must be called!
    data = [data [p; u]];
    r.step(); 
end
    
% Call r.debug() after our experiment is over!
save('data.mat', 'data');
r.debug(); % Do not modify


%%%%%%%%%%%%%%%%%%%%%%%% Place Helper Functions Here %%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%


%function use const velocity to rotate to target_pose from initial pose
function [u, flag] = rotate(initial_pose, target_pose, flag)
    phi = atan2((target_pose(2) -initial_pose(2,1)),(target_pose(1)-initial_pose(1,1)));
	alpha = abs(phi - initial_pose(3,1));
	w = 0.5; %rotate : angular velocity
	rotation_error = 0.01;
	if (alpha <= rotation_error)
		flag= flag + 1;
		u = [0; 0];
		
	else
		u = [0; w];
	end
end
  
    
    
%function use const velocity to go to target_pose from initial pose
function [u,flag] = gohead(initial_pose, target_pose, flag)
dist_v = target_pose(1:2)-initial_pose(1:2,1);
v = 0.08; %go: linear velocity
position_error = 0.05;
if (norm(dist_v) <= position_error)
	u = [0;0];
	flag = flag+1;
	
else	
	u = [v;0];
end 
end

%function use number of iteration to go to target_pose from initial pose

function [u,flag, count] = gohead_iterative(initial_pose, target_pose, flag,count)
dist_v = norm(target_pose(1:2)-initial_pose(1:2,1));
v = 0.08; %go: linear velocity
time_t = dist_v/v ;
num_iteration = ceil(time_t/0.033);%floor or ceil
if count >= num_iteration
    u = [0;0];
	flag=flag+1;
	count = 0;
	
 else   
	u=[v;0];
	count = count+1;
end
end

%closed loop form to go to target_pose from initial pose 
function [u,flag] = pose_vel(initial_pose, target_pose, flag,direc)
dist_v = target_pose(1:2)-initial_pose(1:2,1);
phi = atan2(dist_v(2),dist_v(1));
k = 1;
if direc == 1
	w = k*(phi-initial_pose(3));
else
	w = k*(initial_pose(3)-phi);
end
v = 0.08; %go: linear velocity
position_error = 0.05;
if (norm(dist_v) <= position_error)
	u = [0;0];
	flag = flag+1;
else	
	u = [v;w];
end 
end
%%%%%%%%%%%%%% Do not modify anything outside this area %%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%