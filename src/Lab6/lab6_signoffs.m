%% RBE 3001 Lab 6 Signoff Runner

% Team 1-10

%

% Select one Lab 6 sign-off demonstration by changing signoff_task.

%

%   1 - Camera calibration

%   2 - Camera-robot registration

%   3 - Object detection and classification

%   4 - Object localization

%   5 - Robot movement / pick_up_ball

%   6 - Full automated sorting demonstration

%

% Sign-offs 1-4 require the checkerboard to be visible when the Camera or

% ImageProcessor object is initialized. Sign-off 5 intentionally bypasses

% computer vision and uses a known robot-frame test point.

clc;

close all;

signoff_task = 2;

switch signoff_task

    case 1

        run_signoff_1();

    case 2

        run_signoff_2();

    case 3

        run_signoff_3();

    case 4

        run_signoff_4();

    case 5

        run_signoff_5();

    case 6

        run_signoff_6();

    otherwise

        error('lab6_signoffs:InvalidTask', 'signoff_task must be an integer from 1 through 6.');

end

function run_signoff_1()

%RUN_SIGNOFF_1 Demonstrate intrinsic camera calibration and imaging.

    fprintf('\n=== SIGN-OFF #1: CAMERA CALIBRATION ===\n');

    fprintf('Remove all balls and make sure the full checkerboard is visible.\n');

    input('Press Enter when the checkerboard is clear.', 's');

    camera = Camera();

    camera_image = camera.getImage();

    figure;

    imshow(camera_image);

    title('Sign-off #1: Calibrated Camera Image');

    fprintf('\nCamera object created successfully.\n');

end

function run_signoff_2()

%RUN_SIGNOFF_2 Validate camera-to-robot registration with known points.

    fprintf('\n=== SIGN-OFF #2: CAMERA-ROBOT REGISTRATION ===\n');

    fprintf('Remove all balls and make sure the full checkerboard is visible.\n');

    input('Press Enter when the checkerboard is clear.', 's');

    image_processor = ImageProcessor(debug=false, initialize_camera=true);

    registration_image = image_processor.camera.getImage();

    figure;

    imshow(registration_image);

    title('Click Four Known Checkerboard Points');

    hold on;

    fprintf('\nClick four checkerboard grid intersections whose robot XY coordinates are known.\n');

    [u_points, v_points] = ginput(4);

    pixel_points = [u_points, v_points];

    measured_robot_points = zeros(4, 2);

    for point_index = 1:4

        measured_robot_points(point_index, :) = image_processor.image_to_robot(pixel_points(point_index, :));

        plot(u_points(point_index), v_points(point_index), 'ro', MarkerSize=10, LineWidth=2);

        text(u_points(point_index) + 8, v_points(point_index), sprintf('P%d', point_index), Color='red', FontWeight='bold');

    end

    hold off;

    fprintf('\nConverted image points:\n');

    fprintf('Point      u [px]      v [px]      Robot X [mm]      Robot Y [mm]\n');

    for point_index = 1:4

        fprintf('%3d      %8.2f    %8.2f        %9.2f          %9.2f\n', point_index, pixel_points(point_index, 1), pixel_points(point_index, 2), measured_robot_points(point_index, 1), measured_robot_points(point_index, 2));

    end

    fprintf('\nEnter the known robot-frame coordinates of the four clicked points.\n');

    known_robot_points = zeros(4, 2);

    for point_index = 1:4

        fprintf('\nPoint %d\n', point_index);

        known_robot_points(point_index, 1) = input('Known robot X [mm]: ');

        known_robot_points(point_index, 2) = input('Known robot Y [mm]: ');

    end

    xy_error = measured_robot_points - known_robot_points;

    distance_error = sqrt(sum(xy_error .^ 2, 2));

    fprintf('\nRegistration validation:\n');

    fprintf('Point    Expected X    Expected Y    Measured X    Measured Y    Error [mm]\n');

    for point_index = 1:4

        fprintf('%3d      %9.2f     %9.2f     %9.2f     %9.2f      %8.2f\n', point_index, known_robot_points(point_index, 1), known_robot_points(point_index, 2), measured_robot_points(point_index, 1), measured_robot_points(point_index, 2), distance_error(point_index));

    end

    fprintf('\nMean registration error: %.2f mm\n', mean(distance_error));

    fprintf('Maximum registration error: %.2f mm\n', max(distance_error));

end

function run_signoff_3()

%RUN_SIGNOFF_3 Demonstrate color-based ball detection and classification.

    fprintf('\n=== SIGN-OFF #3: OBJECT DETECTION ===\n');

    fprintf('Start with an EMPTY checkerboard so the static workspace mask can be generated.\n');

    input('Press Enter when the checkerboard is empty.', 's');

    image_processor = ImageProcessor(debug=true, initialize_camera=true);

    empty_image = image_processor.camera.getImage();

    image_processor.generate_static_mask(image=empty_image);

    fprintf('\nStatic workspace mask generated.\n');

    fprintf('Place the green, red, orange, and yellow balls in the usable workspace.\n');

    input('Press Enter when all four balls are in place.', 's');

    balls = image_processor.detect_balls(correct_positions=false);

    fprintf('\nDetected balls:\n');

    fprintf('Ball       Color       u [px]       v [px]\n');

    for ball_index = 1:numel(balls)

        fprintf('%3d        %-7s     %8.2f     %8.2f\n', ball_index, char(balls(ball_index).Color), balls(ball_index).Centroid(1), balls(ball_index).Centroid(2));

    end

    fprintf('\nDetected ball count: %d\n', numel(balls));

    if numel(balls) == 4

        fprintf('All four balls were detected.\n');

    else

        fprintf('Expected four balls. Check the debug masks before sign-off.\n');

    end

end

function run_signoff_4()

%RUN_SIGNOFF_4 Demonstrate corrected robot-frame object localization.

    fprintf('\n=== SIGN-OFF #4: OBJECT LOCALIZATION ===\n');

    fprintf('Start with an EMPTY checkerboard so the static workspace mask can be generated.\n');

    input('Press Enter when the checkerboard is empty.', 's');

    image_processor = ImageProcessor(debug=true, initialize_camera=true);

    empty_image = image_processor.camera.getImage();

    image_processor.generate_static_mask(image=empty_image);

    fprintf('\nPlace one or more balls in the workspace.\n');

    input('Press Enter when the balls are in place.', 's');

    balls = image_processor.detect_balls();

    fprintf('\nLocalized ball targets:\n');

    fprintf('Ball    Color      Flat X      Flat Y    Corrected X    Corrected Y      Z      XY Correction\n');

    for ball_index = 1:numel(balls)

        flat_robot_xy = image_processor.image_to_robot(balls(ball_index).Centroid);

        corrected_position = balls(ball_index).robotPos;

        correction_xy = corrected_position(1:2) - flat_robot_xy;

        correction_distance = norm(correction_xy);

        fprintf('%3d     %-7s   %8.2f    %8.2f      %8.2f       %8.2f    %6.2f       %8.2f\n', ball_index, char(balls(ball_index).Color), flat_robot_xy(1), flat_robot_xy(2), corrected_position(1), corrected_position(2), corrected_position(3), correction_distance);

    end

end

function run_signoff_5()

%RUN_SIGNOFF_5 Demonstrate robot motion using a known test location.

    fprintf('\n=== SIGN-OFF #5: ROBOT MOVEMENT ===\n');

    fprintf('This sign-off intentionally does not use the camera or ImageProcessor.\n');

    robot = Robot();

    % Known checkerboard test point transformed into the robot frame.

    ball_xy = [138.09, -1.39];

    ball_color = "red";

    fprintf('\nUse the RED ball for this sign-off.\n');

    fprintf('Place the center of the red ball at checkerboard coordinate [100, 50] mm.\n');

    fprintf('Equivalent robot-frame target: [%.2f, %.2f] mm\n', ball_xy(1), ball_xy(2));

    fprintf('This is 100 mm along the checkerboard X direction and 50 mm along its Y direction from the checkerboard origin.\n');

    input('Press Enter when the red ball is at the marked test position.', 's');

    fprintf('\nRunning pick_up_ball at [%.2f, %.2f] for %s.\n', ball_xy(1), ball_xy(2), char(ball_color));

    robot.pick_up_ball(ball_xy, ball_color);

    fprintf('\nSIGN-OFF #5 MOTION COMPLETE\n');

end

function run_signoff_6()

%RUN_SIGNOFF_6 Run the continuous automated color-sorting demonstration.

    fprintf('\n=== SIGN-OFF #6: FULL AUTOMATED SORTING DEMO ===\n');

    fprintf('The system will detect all balls currently in the workspace, sort them, return home once, and then look for the next batch.\n');

    fprintf('Press Ctrl+C in the Command Window to stop the continuous demo.\n');

    fprintf('\nStart with an EMPTY checkerboard so the static workspace mask can be generated.\n');

    input('Press Enter when the checkerboard is empty.', 's');

    image_processor = ImageProcessor(debug=true, initialize_camera=true);

    empty_image = image_processor.camera.getImage();

    image_processor.generate_static_mask(image=empty_image);

    robot = Robot();

    fprintf('\nStatic workspace mask generated and robot initialized.\n');

    fprintf('Place any combination of the green, red, orange, and yellow balls in the workspace.\n');

    input('Press Enter to start the autonomous sorter.', 's');

    target_colors = ["green", "red", "orange", "yellow"];

    while true

        balls = image_processor.detect_balls();

        if isempty(balls)

            fprintf('No balls detected. Waiting for a new batch.\n');

            pause(0.5);

            continue;

        end

        fprintf('\nDetected %d ball(s).\n', numel(balls));

        detected_colors = [balls.Color];

        sorted_ball_count = 0;

        for color_index = 1:numel(target_colors)

            target_color = target_colors(color_index);

            ball_index = find(detected_colors == target_color, 1);

            if isempty(ball_index)

                continue;

            end

            ball = balls(ball_index);

            fprintf('\nPicking up %s ball at [%.2f, %.2f]\n', char(ball.Color), ball.robotPos(1), ball.robotPos(2));

            robot.pick_up_ball(ball.robotPos(1:2), ball.Color);

            sorted_ball_count = sorted_ball_count + 1;

            fprintf('%s ball complete.\n', upper(char(ball.Color)));

        end

        if sorted_ball_count > 0

            fprintf('\nBatch complete. Returning home once.\n');

            robot.blocking_js_move(robot.home_position, time=2);

        end

        fprintf('\nLooking for the next batch of balls.\n');

        pause(0.5);

    end

end
