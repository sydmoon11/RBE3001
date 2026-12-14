classdef Camera < handle
    %CAMERA Camera interface for RBE 3001 Lab 6.
    %
    % Automatically searches for a working webcam, preferring the Sonix
    % USB camera used by the Lab 6 setup. The class loads saved intrinsic
    % calibration parameters and determines the camera pose relative to
    % the checkerboard workspace.

    properties
        params;      % Camera parameters
        cam;         % Webcam object
        cam_pose;    % Camera pose transformation matrix
        cam_IS;      % Camera intrinsics
        cam_R;       % Camera rotation matrix
        cam_T;       % Camera translation vector
        cam_TForm;   % Camera rigid 3D transform
    end

    methods
        function self = Camera()
            %CAMERA Construct and initialize the camera system.
            self.cam = Camera.find_camera();
            self.params = self.calibrate();
            [self.cam_IS, self.cam_pose] = self.calculateCameraPos();
        end

        function tForm = getTForm(self)
            %GETTFORM Return the camera rigid transformation.
            tForm = self.cam_TForm;
        end

        function cam_pose = getCameraPose(self)
            %GETCAMERAPOSE Return the camera pose matrix.
            cam_pose = self.cam_pose;
        end

        function cam_IS = getCameraInstrinsics(self)
            %GETCAMERAINSTRINSICS Return the camera intrinsics.
            cam_IS = self.cam_IS;
        end

        function cam_R = getRotationMatrix(self)
            %GETROTATIONMATRIX Return the camera rotation matrix.
            cam_R = self.cam_R;
        end

        function cam_T = getTranslationVector(self)
            %GETTRANSLATIONVECTOR Return the camera translation vector.
            cam_T = self.cam_T;
        end

        function shutdown(self)
            %SHUTDOWN Release the webcam object.
            self.cam = [];
        end

        function params = calibrate(~)
            %CALIBRATE Load the saved intrinsic camera calibration.
            %
            % Uses camcalib.m to load the previously generated fisheye
            % camera calibration parameters.

            params = 0;

            try
                disp("Clear surface of any items, then press any key to continue");
                pause;
                disp("Calibrating");
                camcalib;
                params = cameraParams;
                disp("Camera calibration complete!");
            catch exception
                msg = getReport(exception);
                disp(msg);
                disp("No camera calibration file found. Please run camera calibration.");
            end
        end

        function img = getImage(self)
            %GETIMAGE Capture and undistort one camera image.
            raw_img = snapshot(self.cam);


            [img, ~] = undistortFisheyeImage(raw_img, self.params.Intrinsics, 'OutputView', 'full');
        end

        function [newIs, pose] = calculateCameraPos(self)
            %CALCULATECAMERAPOS Determine camera pose from the checkerboard.
            %
            % Detects the checkerboard in the current camera image and uses
            % its calibrated world points to determine the extrinsic camera
            % rotation and translation.

            %% Capture Camera Image
            raw_img = snapshot(self.cam);

            %% Undistort Image
            [img, newIs] = undistortFisheyeImage(raw_img, self.params.Intrinsics, 'OutputView', 'full');

            %% Detect Checkerboard
            [imagePoints, boardSize] = detectCheckerboardPoints(img, 'PartialDetections', false);

            if isempty(imagePoints)
                error('Camera:CheckerboardNotFound', 'The checkerboard could not be detected.');
            end

            %% Match Calibration World Points
            maximum_checkerboard_y = (boardSize(1) - 1) * 25;
            self.params.WorldPoints = self.params.WorldPoints(self.params.WorldPoints(:, 2) <= maximum_checkerboard_y, :);

            worldPointSize = size(self.params.WorldPoints);
            imagePointSize = size(imagePoints);

            fprintf("World Points is %d x %d\n", worldPointSize(1), worldPointSize(2));
            fprintf("Image Points is %d x %d\n", imagePointSize(1), imagePointSize(2));
            fprintf("The checkerboard is %d squares long x %d squares wide\n", boardSize(1), boardSize(2));

            if worldPointSize(1) ~= imagePointSize(1)
                error('Camera:PointCountMismatch', 'Detected %d image points but calibration contains %d matching world points.', imagePointSize(1), worldPointSize(1));
            end

            %% Calculate Extrinsic Transformation
            [R, t] = extrinsics(imagePoints, self.params.WorldPoints, newIs);

            self.cam_R = R;
            self.cam_T = t;

            self.cam_TForm = rigid3d([
                self.cam_R, zeros(3, 1);
                self.cam_T, 1
            ]);

            pose = [
                R, t';
                0, 0, 0, 1
            ];
        end
    end

    methods (Static, Access = private)
        function cam = find_camera()
            %FIND_CAMERA Automatically locate a working webcam.
            %
            % Searches all webcams detected by MATLAB, prioritizes cameras
            % with "Sonix" in their name, and verifies each candidate by
            % capturing a valid RGB image.

            camera_list = webcamlist;

            if isempty(camera_list)
                error('Camera:NoWebcam', 'No webcams were detected by MATLAB.');
            end

            camera_names = string(camera_list);

            fprintf("\nAvailable cameras:\n");
            for camera_index = 1:numel(camera_names)
                fprintf("  %d: %s\n", camera_index, camera_names(camera_index));
            end

            %% Prefer the Lab Sonix Camera
            preferred_indices = find(contains(lower(camera_names), "sonix"));
            all_indices = 1:numel(camera_names);
            other_indices = all_indices(~ismember(all_indices, preferred_indices));
            test_order = [preferred_indices(:); other_indices(:)];

            fprintf("\nSearching for Lab 6 camera...\n");

            %% Test Each Camera
            for order_index = 1:numel(test_order)
                camera_index = test_order(order_index);

                try
                    fprintf("Trying camera %d: %s\n", camera_index, camera_names(camera_index));

                    candidate = webcam(camera_index);
                    test_image = snapshot(candidate);

                    valid_image = ~isempty(test_image);
                    valid_image = valid_image && ndims(test_image) == 3;

                    if valid_image
                        valid_image = size(test_image, 3) == 3;
                    end

                    if valid_image
                        cam = candidate;
                        fprintf("Camera selected: %d - %s\n\n", camera_index, camera_names(camera_index));
                        return;
                    end

                    clear candidate
                catch camera_error
                    fprintf("Camera %d unavailable: %s\n", camera_index, camera_error.message);

                    if exist('candidate', 'var')
                        clear candidate
                    end
                end
            end

            error('Camera:NoWorkingWebcam', 'MATLAB detected webcams, but none could provide a valid RGB image.');
        end
    end
end