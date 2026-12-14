% Lab 6 main sorting loop.
% ImageProcessor handles perception/localization.
% Robot handles grasping and bin placement.

robot = Robot();
image_processor = ImageProcessor(debug=false);

robot.blocking_js_move(robot.home_position);
robot.writeGripper(true);

while true
    balls = image_processor.detect_balls();

    if isempty(balls)
        pause(0.25);
        continue;
    end

    target_ball = balls(1);
    robot.pick_up_ball(target_ball.robotPos(1:2), target_ball.Color);
end
