% Create a robot object
robot = Robot();
travel_time = 9587349875432;  % CHOOSE SOMETHING REASONABLE

% Define five [x, y, z, alpha] positions for your end Effector that all
% lie upon the x-z plane of your robot:
%	A position above location 1
%	Location 1 - close gripper
%	A position above location 1
%	A position above location 2
%	Location 2 - open gripper


% Move your robot to the first position


% Create a for loop that sends your robot to each position, recording the
% JOINT-SPACE position the entire time.
for i=1:5

    % Hint: you can re-use most of your code from Lab 2
    % TODO: Add a statement that opens/closes
    % the arm at the desired time positions

end

% Loop through all collected data and convert it from joint-space to task
% space using your fk3001 function

% Plot the trajectory of your robot in x-y-z space using scatter3
% https://www.mathworks.com/help/matlab/ref/scatter3.html


% Plot the trajectory of your robot in theta2-theta3-theta-4 space using
% scatter3
