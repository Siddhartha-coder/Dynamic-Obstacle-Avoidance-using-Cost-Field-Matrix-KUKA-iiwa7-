%% KUKA iiwa7 — Dynamic Obstacle Avoidance with Final Heatmap and Single PDF Export
clc; clear; close all;

%% Load robot
robot = loadrobot('kukaIiwa7','DataFormat','row');
homeConfig = homeConfiguration(robot);

%% Workspace parameters
maxReach = 1.1;  % meters
res = 0.05;
x_limits = [-maxReach maxReach];
y_limits = [-maxReach maxReach];
z_limits = [0 maxReach];

%% Display workspace end points
disp('--- KUKA iiwa7 Workspace End Points ---');
disp(['X ends: ', num2str(x_limits)]);
disp(['Y ends: ', num2str(y_limits)]);
disp(['Z ends: ', num2str(z_limits)]);

%% Start and Target Points
start_point = tform2trvec(getTransform(robot, homeConfig, robot.BodyNames{end})); % Home EE position
disp(['Robot starting from home position: ', num2str(start_point)]);

disp('Enter target coordinates in meters:');
tx = input('Target X (m): '); 
ty = input('Target Y (m): '); 
tz = input('Target Z (m): ');
target_point = [tx, ty, tz];

% --- Check if target is inside workspace
if any(target_point < [x_limits(1) y_limits(1) z_limits(1)]) || ...
   any(target_point > [x_limits(2) y_limits(2) z_limits(2)])
    error('Target point is outside the workspace. Simulation terminated.');
end

%% Obstacles
obs1 = collisionBox(0.2,0.2,0.2);
obs2 = collisionBox(0.2,0.2,0.2);
obs3 = collisionBox(0.2,0.2,0.2);
obstacles = {obs1, obs2, obs3};

nSteps = 100;
obs1_pathY = linspace(-0.6, 0.6, nSteps);
obs2_pathX = linspace(-0.6, 0.6, nSteps);
obs3_pathZ = linspace(0.55, 0.9, nSteps);

%% Figure setup for animation
figure('Name','Robot Dynamic Path','Color','w'); ax = axes; hold on; grid on; axis equal;
xlabel('X'); ylabel('Y'); zlabel('Z'); xlim(x_limits); ylim(y_limits); zlim(z_limits);
title('KUKA Robot with Dynamic Obstacles');

%% IK setup
ik = inverseKinematics('RigidBodyTree',robot);
weights = [1 1 1 0.25 0.25 0.25];
initialguess = homeConfig;
endEffector = robot.BodyNames{end};

%% Helper function
world2grid = @(p) round([(p(1)-x_limits(1))/res+1, (p(2)-y_limits(1))/res+1]);

%% Initialize robot position
current_pos = start_point;

%% Storage for cost field iterations
costFieldIterations = {};
final_path_points = [];

%% --- Dynamic replanning loop ---
t = 1;
while norm(current_pos - target_point) > 0.05
    % --- Update obstacles positions ---
    obs1.Pose = trvec2tform([0.6, obs1_pathY(mod(t,nSteps)+1), 0.5]);
    obs2.Pose = trvec2tform([obs2_pathX(mod(t,nSteps)+1), 0.6, 0.6]);
    obs3.Pose = trvec2tform([0.0, 0.7, obs3_pathZ(mod(t,nSteps)+1)]);
    
    % --- Build dynamic cost map ---
    [xGrid,yGrid] = ndgrid(x_limits(1):res:x_limits(2), y_limits(1):res:y_limits(2));
    costmap = zeros(size(xGrid));
    sigma = 0.25;
    for i=1:numel(obstacles)
        center = tform2trvec(obstacles{i}.Pose);
        dist = sqrt((xGrid-center(1)).^2 + (yGrid-center(2)).^2);
        costmap = costmap + exp(-dist.^2/(2*sigma^2));
    end
    costmap = costmap / max(costmap(:)) + 0.01;  % normalize + base cost
    costFieldIterations{end+1} = costmap;
    
    % --- Compute Dijkstra path from current_pos to target ---
    startIdx = world2grid(current_pos(1:2));
    goalIdx = world2grid(target_point(1:2));
    
    visited = false(size(costmap));
    distMap = inf(size(costmap));
    parent = cell(size(costmap));
    distMap(startIdx(1),startIdx(2)) = 0;
    queue = [startIdx 0];
    dirs = [1 0; -1 0; 0 1; 0 -1; 1 1; 1 -1; -1 1; -1 -1];

    while ~isempty(queue)
        [~,idx] = min(queue(:,3));
        node = queue(idx,1:2); queue(idx,:)=[];
        if visited(node(1),node(2)), continue; end
        visited(node(1),node(2)) = true;
        if all(node==goalIdx), break; end
        for d=1:size(dirs,1)
            n=node+dirs(d,:);
            if any(n<1)||n(1)>size(costmap,1)||n(2)>size(costmap,2), continue; end
            newDist = distMap(node(1),node(2)) + costmap(n(1),n(2));
            if newDist<distMap(n(1),n(2))
                distMap(n(1),n(2)) = newDist;
                parent{n(1),n(2)} = node;
                queue = [queue;n newDist];
            end
        end
    end
    
    % Reconstruct path
    pathIdx = goalIdx; path = goalIdx;
    while ~isempty(parent{pathIdx(1),pathIdx(2)})
        pathIdx = parent{pathIdx(1),pathIdx(2)};
        path = [pathIdx; path];
    end
    path_points = [x_limits(1)+(path(:,1)-1)*res, ...
                   y_limits(1)+(path(:,2)-1)*res, ...
                   linspace(current_pos(3), target_point(3), size(path,1))'];
    final_path_points = [final_path_points; path_points];
    
    % --- Move robot along first few points of path ---
    stepMove = min(3, size(path_points,1));
    for k=1:stepMove
        cla(ax);
        for i=1:numel(obstacles), show(obstacles{i}, 'Parent', ax); end
        tgtPose = trvec2tform(path_points(k,:));
        [configSol, ~] = ik(endEffector, tgtPose, weights, initialguess);
        initialguess = configSol;
        show(robot, configSol,'Parent',ax,'PreservePlot',true);
        view(135,30); drawnow; pause(0.05);
        current_pos = path_points(k,:);
    end
    
    t = t + 1;
end

%% --- Display final cost field heatmap with path overlay ---
finalCostMap = costFieldIterations{end};
figure('Name','Final Cost Field with Path','Color','w');
imagesc(y_limits, x_limits, finalCostMap); 
colormap(jet); colorbar;
set(gca,'YDir','normal'); xlabel('Y (m)'); ylabel('X (m)'); hold on;
plot(final_path_points(:,2), final_path_points(:,1), 'w.-','LineWidth',1.5,'MarkerSize',10);
plot(start_point(2), start_point(1), 'go','MarkerFaceColor','g'); % start
plot(target_point(2), target_point(1), 'ro','MarkerFaceColor','r'); % target
title('Final Cost Field Heatmap with Robot Path');

%% --- Save all iterations in a single PDF ---
pdfFileName = 'CostFieldIterations.pdf';
for k=1:numel(costFieldIterations)
    fig = figure('Visible','off');
    imagesc(y_limits, x_limits, costFieldIterations{k}); colormap(jet); colorbar;
    set(gca,'YDir','normal'); xlabel('Y (m)'); ylabel('X (m)');
    title(['Cost Field Iteration ', num2str(k)]);
    
    % Append each figure to the same PDF
    exportgraphics(fig, pdfFileName, 'Append', true);
    close(fig);
end

%% --- Save iterations as .mat ---
save('costFieldIterations.mat','costFieldIterations');

disp([' Robot reached target. All iterations saved in ', pdfFileName, ' and costFieldIterations.mat']);
