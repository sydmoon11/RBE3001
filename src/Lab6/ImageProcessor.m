classdef ImageProcessor < handle
    %IMAGEPROCESSOR Lab 6 camera-based object detection and localization.
    %
    % Detects colored balls inside the checkerboard workspace, converts
    % image centroids into robot-base coordinates, and corrects the
    % projected position for object height above the checkerboard.
    %
    % Debug mode displays intermediate workspace masks, color masks,
    % detected centroids, and final labeled detections.

    properties
        camera
        debug = false
        static_mask = []

        % Checkerboard frame measured relative to the robot base frame.
        checkerboard_to_robot = [
            -0.003335, 0.999994, 0, 88.42;
             0.999994, 0.003335, 0, -101.56;
             0,        0,       -1, 0;
             0,        0,        0, 1
        ]

        % Ball colors used by the sorter.
        color_names = ["green", "red", "orange", "yellow"]

        % Measured RGB samples retained for documentation and future tuning.
        color_reference_rgb = [
            107, 159, 130;
            203, 143, 129;
            137, 159, 135;
            210, 172, 120;
            185, 175, 106
        ]
    end

    methods
        function self = ImageProcessor(nvargs)
            %IMAGEPROCESSOR Configure the Lab 6 image-processing system.
            %
            % Name-value arguments:
            %   debug              Show intermediate processing figures
            %   initialize_camera  Create a Camera object during construction

            arguments
                nvargs.debug logical = false
                nvargs.initialize_camera logical = true
            end

            self.debug = nvargs.debug;

            if nvargs.initialize_camera
                self.camera = Camera();
            else
                self.camera = [];
            end
        end

        function mask = generate_static_mask(self, nvargs)
            %GENERATE_STATIC_MASK Build a checkerboard workspace mask.
            %
            % Detects checkerboard corners, forms their convex hull, expands
            % the hull by a configurable margin, and stores the resulting
            % binary workspace mask.
            %
            % Name-value arguments:
            %   image   RGB image; captured from the camera if omitted
            %   margin  Radial expansion around the checkerboard [pixels]
            %
            % Output:
            %   mask    Logical image defining the valid workspace

            arguments
                self ImageProcessor
                nvargs.image = []
                nvargs.margin double = 35
            end

            if nvargs.margin < 0
                error('ImageProcessor:generate_static_mask:InvalidMargin', 'margin must be nonnegative.');
            end

            image = nvargs.image;

            if isempty(image)
                if isempty(self.camera)
                    error('ImageProcessor:generate_static_mask:NoCamera', 'Provide an image when initialize_camera=false.');
                end

                image = self.camera.getImage();
            end

            [checker_points, ~] = detectCheckerboardPoints(image, PartialDetections=false);

            if isempty(checker_points)
                error('ImageProcessor:generate_static_mask:CheckerboardNotFound', 'The checkerboard could not be detected.');
            end

            checker_points = checker_points(all(isfinite(checker_points), 2), :);

            if size(checker_points, 1) < 3
                error('ImageProcessor:generate_static_mask:InsufficientPoints', 'At least three checkerboard points are required.');
            end

            hull_indices = convhull(checker_points(:, 1), checker_points(:, 2));

            if numel(hull_indices) > 1
                hull_indices = hull_indices(1:end - 1);
            end

            polygon = checker_points(hull_indices, :);
            polygon_center = mean(polygon, 1);
            radial_vectors = polygon - polygon_center;
            radial_lengths = sqrt(sum(radial_vectors .^ 2, 2));
            radial_lengths = max(radial_lengths, eps);

            % Expand the workspace outward from the checkerboard center.
            expansion_scale = (radial_lengths + nvargs.margin) ./ radial_lengths;
            expanded_polygon = polygon_center + radial_vectors .* expansion_scale;

            image_height = size(image, 1);
            image_width = size(image, 2);

            expanded_polygon(:, 1) = min(max(expanded_polygon(:, 1), 1), image_width);
            expanded_polygon(:, 2) = min(max(expanded_polygon(:, 2), 1), image_height);

            mask = poly2mask(expanded_polygon(:, 1), expanded_polygon(:, 2), image_height, image_width);
            self.static_mask = mask;

            if self.debug
                masked_image = image;
                masked_image(repmat(~mask, [1, 1, 3])) = 0;

                figure;
                imshow(masked_image);
                hold on;

                closed_x = [expanded_polygon(:, 1); expanded_polygon(1, 1)];
                closed_y = [expanded_polygon(:, 2); expanded_polygon(1, 2)];

                plot(closed_x, closed_y, 'LineWidth', 2);
                title('Lab 6 Static Workspace Mask');
                hold off;
            end
        end

        function p_robot = image_to_robot(self, uvpos)
            %IMAGE_TO_ROBOT Convert image coordinates to robot-base XY.
            %
            % Input:
            %   uvpos    [u, v] image coordinates [pixels]
            %
            % Output:
            %   p_robot  [x, y] coordinates in the robot base frame [mm]
            %
            % pointsToWorld first projects the pixel onto the checkerboard
            % plane. The checkerboard-to-robot transform then expresses that
            % point in the robot base frame.

            if isempty(self.camera)
                error('ImageProcessor:image_to_robot:NoCamera', 'Camera calibration is required.');
            end

            invalid_size = numel(uvpos) ~= 2;
            invalid_value = any(~isfinite(uvpos), 'all');

            if invalid_size || invalid_value
                error('ImageProcessor:image_to_robot:InvalidPoint', 'uvpos must contain finite [u, v] coordinates.');
            end

            uvpos = reshape(uvpos, 1, 2);

            checker_xy = pointsToWorld(self.camera.cam_IS, self.camera.cam_R, self.camera.cam_T, uvpos);
            checker_point = [checker_xy(1); checker_xy(2); 0; 1];

            robot_point = self.checkerboard_to_robot * checker_point;
            robot_point = robot_point ./ robot_point(4);

            p_robot = robot_point(1:2).';
        end

        function uv_centroids = detect_centroids(self, image, nvargs)
            %DETECT_CENTROIDS Find sufficiently large circular blobs.
            %
            % Accepts either an RGB masked image or a binary mask, removes
            % small regions, fills holes, and rejects blobs below the
            % requested circularity.
            %
            % Inputs:
            %   image             RGB masked image or binary image
            %
            % Name-value arguments:
            %   min_size          Minimum connected-component area [pixels]
            %   min_circularity   Minimum region circularity [0, 1]
            %
            % Output:
            %   uv_centroids      N-by-2 image centroid coordinates [pixels]

            arguments
                self ImageProcessor
                image
                nvargs.min_size double = 700
                nvargs.min_circularity double = 0.50
            end

            if nvargs.min_size < 0
                error('ImageProcessor:detect_centroids:InvalidArea', 'min_size must be nonnegative.');
            end

            invalid_circularity = nvargs.min_circularity < 0 || nvargs.min_circularity > 1;

            if invalid_circularity
                error('ImageProcessor:detect_centroids:InvalidCircularity', 'min_circularity must be between 0 and 1.');
            end

            if ndims(image) == 3
                binary_image = any(image ~= 0, 3);
            else
                binary_image = image ~= 0;
            end

            binary_image = logical(binary_image);
            binary_image = bwareaopen(binary_image, max(1, round(nvargs.min_size)));
            binary_image = imfill(binary_image, 'holes');

            regions = regionprops(binary_image, 'Centroid', 'Area', 'Circularity');

            if isempty(regions)
                uv_centroids = zeros(0, 2);
                return;
            end

            areas = [regions.Area];
            circularities = [regions.Circularity];
            valid_regions = areas >= nvargs.min_size & circularities >= nvargs.min_circularity;

            regions = regions(valid_regions);

            if isempty(regions)
                uv_centroids = zeros(0, 2);
            else
                uv_centroids = cat(1, regions.Centroid);
            end

            if self.debug
                figure;
                imshow(binary_image);
                hold on;

                if ~isempty(uv_centroids)
                    plot(uv_centroids(:, 1), uv_centroids(:, 2), 'o', MarkerSize=10, LineWidth=2);
                end

                title('Detected Blob Centroids');
                hold off;
            end
        end

        function ts_centroids = correct_centroids(self, centroids, nvargs)
            %CORRECT_CENTROIDS Correct projection for object-center height.
            %
            % pointsToWorld returns the intersection of each camera ray with
            % the checkerboard plane. This method moves that point along the
            % same camera ray until it reaches the requested object height.
            %
            % Inputs:
            %   centroids      N-by-2 image centroid coordinates [pixels]
            %
            % Name-value arguments:
            %   ball_z         Object-center height above checkerboard [mm]
            %
            % Output:
            %   ts_centroids   N-by-3 corrected robot coordinates [mm]

            arguments
                self ImageProcessor
                centroids double
                nvargs.ball_z double = 10
            end

            if isempty(self.camera)
                error('ImageProcessor:correct_centroids:NoCamera', 'Camera calibration is required.');
            end

            if size(centroids, 2) ~= 2
                error('ImageProcessor:correct_centroids:InvalidCentroids', 'centroids must be an N-by-2 matrix.');
            end

            if nvargs.ball_z < 0
                error('ImageProcessor:correct_centroids:InvalidBallHeight', 'ball_z must be nonnegative.');
            end

            if isempty(centroids)
                ts_centroids = zeros(0, 3);
                return;
            end

            % Express the calibrated camera center in the robot base frame.
            camera_center_checker = -self.camera.cam_R * self.camera.cam_T(:);
            camera_center_h = self.checkerboard_to_robot * [camera_center_checker; 1];
            camera_center_h = camera_center_h ./ camera_center_h(4);
            camera_center_robot = camera_center_h(1:3).';

            checker_origin_h = self.checkerboard_to_robot * [0; 0; 0; 1];
            checker_origin_h = checker_origin_h ./ checker_origin_h(4);

            board_z = checker_origin_h(3);
            target_z = board_z + nvargs.ball_z;

            % Use one ray scale because the target plane is parallel to the board.
            ray_denominator = board_z - camera_center_robot(3);

            if abs(ray_denominator) < 1e-9
                error('ImageProcessor:correct_centroids:InvalidCameraGeometry', 'Camera center cannot lie in the checkerboard plane.');
            end

            ray_scale = (target_z - camera_center_robot(3)) / ray_denominator;

            centroid_count = size(centroids, 1);
            ts_centroids = zeros(centroid_count, 3);

            for centroid_index = 1:centroid_count
                board_xy = self.image_to_robot(centroids(centroid_index, :));
                board_point = [board_xy, board_z];

                corrected_point = camera_center_robot + ray_scale * (board_point - camera_center_robot);
                corrected_point(3) = target_z;

                ts_centroids(centroid_index, :) = corrected_point;
            end
        end

        function balls = detect_balls(self, nvargs)
            %DETECT_BALLS Detect ball color, centroid, and robot position.
            %
            % Creates HSV color masks inside the checkerboard workspace,
            % detects circular blobs, merges duplicate detections, and
            % optionally corrects their robot positions for ball height.
            %
            % Name-value arguments:
            %   image              RGB image; captured if omitted
            %   use_static_mask    Restrict detection to checkerboard workspace
            %   correct_positions  Apply height correction to robot coordinates
            %   margin             Workspace-mask expansion [pixels]
            %   min_size           Minimum blob area [pixels]
            %   min_circularity    Minimum blob circularity [0, 1]
            %   ball_z             Ball-center height above checkerboard [mm]
            %   merge_distance     Duplicate-centroid merge radius [pixels]
            %
            % Output:
            %   balls              Structure array with Centroid, Color,
            %                      and robotPos fields

            arguments
                self ImageProcessor
                nvargs.image = []
                nvargs.use_static_mask logical = true
                nvargs.correct_positions logical = true
                nvargs.margin double = 35
                nvargs.min_size double = 700
                nvargs.min_circularity double = 0.50
                nvargs.ball_z double = 10
                nvargs.merge_distance double = 35
            end

            image = nvargs.image;

            if isempty(image)
                if isempty(self.camera)
                    error('ImageProcessor:detect_balls:NoCamera', 'Provide an image when initialize_camera=false.');
                end

                image = self.camera.getImage();
            end

            invalid_image = ndims(image) ~= 3 || size(image, 3) ~= 3;

            if invalid_image
                error('ImageProcessor:detect_balls:InvalidImage', 'detect_balls requires an RGB image.');
            end

            image_height = size(image, 1);
            image_width = size(image, 2);

            if nvargs.use_static_mask
                mask_missing = isempty(self.static_mask);
                mask_wrong_size = false;

                if ~mask_missing
                    mask_wrong_size = size(self.static_mask, 1) ~= image_height || size(self.static_mask, 2) ~= image_width;
                end

                if mask_missing || mask_wrong_size
                    workspace_mask = self.generate_static_mask(image=image, margin=nvargs.margin);
                else
                    workspace_mask = self.static_mask;
                end
            else
                workspace_mask = true(image_height, image_width);
            end

            color_masks = self.create_color_masks(image, workspace_mask);

            centroid_groups = cell(numel(self.color_names), 1);
            color_groups = cell(numel(self.color_names), 1);

            for color_index = 1:numel(self.color_names)
                color_mask = color_masks{color_index};
                color_centroids = self.detect_centroids(color_mask, min_size=nvargs.min_size, min_circularity=nvargs.min_circularity);

                detection_count = size(color_centroids, 1);
                centroid_groups{color_index} = color_centroids;
                color_groups{color_index} = repmat(self.color_names(color_index), detection_count, 1);

                if self.debug
                    figure;
                    imshow(color_mask);

                    mask_title = sprintf('%s Ball Mask', upper(self.color_names(color_index)));
                    title(mask_title);
                end
            end

            all_centroids = vertcat(centroid_groups{:});
            all_colors = vertcat(color_groups{:});

            balls = struct('Centroid', {}, 'Color', {}, 'robotPos', {});

            if isempty(all_centroids)
                return;
            end

            % Merge overlapping color detections before localization.
            [all_centroids, all_colors] = self.merge_close_detections(image, all_centroids, all_colors, nvargs.merge_distance);

            if nvargs.correct_positions
                robot_positions = self.correct_centroids(all_centroids, ball_z=nvargs.ball_z);
            else
                robot_positions = nan(size(all_centroids, 1), 3);
            end

            ball_count = size(all_centroids, 1);
            balls = repmat(struct('Centroid', [], 'Color', "", 'robotPos', []), ball_count, 1);

            for ball_index = 1:ball_count
                balls(ball_index).Centroid = all_centroids(ball_index, :);
                balls(ball_index).Color = all_colors(ball_index);
                balls(ball_index).robotPos = robot_positions(ball_index, :);
            end

            if self.debug
                figure;
                imshow(image);
                hold on;

                for ball_index = 1:numel(balls)
                    centroid = balls(ball_index).Centroid;
                    color_name = balls(ball_index).Color;
                    marker_color = self.get_plot_color(color_name);

                    plot(centroid(1), centroid(2), 'o', MarkerSize=12, LineWidth=2, Color=marker_color);
                    text(centroid(1) + 8, centroid(2), color_name, Color=marker_color, FontWeight='bold');
                end

                title('Lab 6 Ball Detections');
                hold off;
            end
        end
    end

    methods (Access = private)
        function color_masks = create_color_masks(self, image, workspace_mask)
            %CREATE_COLOR_MASKS Segment configured ball colors in HSV space.
            %
            % Inputs:
            %   image           RGB camera image
            %   workspace_mask  Logical mask defining the valid workspace
            %
            % Output:
            %   color_masks     One cleaned logical mask per configured color

            hsv_image = rgb2hsv(image);
            hue = hsv_image(:, :, 1) * 360;
            saturation = hsv_image(:, :, 2);

            color_count = numel(self.color_names);
            color_masks = cell(color_count, 1);

            minimum_color_saturation = 0.22;

            for color_index = 1:color_count
                current_color = self.color_names(color_index);

                switch current_color
                    case "red"
                        color_mask = saturation >= minimum_color_saturation & (hue < 23 | hue >= 345);
                    case "orange"
                        color_mask = saturation >= minimum_color_saturation & hue >= 23 & hue < 40;
                    case "yellow"
                        color_mask = saturation >= minimum_color_saturation & hue >= 40 & hue < 80;
                    case "green"
                        color_mask = saturation >= minimum_color_saturation & hue >= 80 & hue < 190;
                    case "grey"
                        color_mask = saturation < maximum_grey_saturation & value >= 0.40 & value <= 0.75;
                    otherwise
                        color_mask = false(size(workspace_mask));
                end

                color_mask = color_mask & workspace_mask;
                color_mask = bwareaopen(color_mask, 50);
                color_mask = imfill(color_mask, 'holes');

                color_masks{color_index} = color_mask;

                if self.debug
                    masked_color_image = image;
                    masked_color_image(repmat(~color_mask, [1, 1, 3])) = 0;

                    figure;
                    imshow(masked_color_image);

                    plot_color = self.get_plot_color(current_color);
                    title(sprintf('%s Ball Mask', upper(char(current_color))), Color=plot_color);
                end
            end
        end

        function [merged_centroids, merged_colors] = merge_close_detections(self, image, centroids, colors, merge_distance)
            %MERGE_CLOSE_DETECTIONS Merge nearby detections of the same ball.
            %
            % Detections within merge_distance are grouped into one centroid.
            % If a group contains conflicting color labels, the merged
            % centroid is reclassified from a local image patch.
            %
            % Inputs:
            %   image             RGB camera image
            %   centroids         N-by-2 image centroids [pixels]
            %   colors            N-by-1 detected color labels
            %   merge_distance    Maximum grouping distance [pixels]
            %
            % Outputs:
            %   merged_centroids  M-by-2 merged image centroids [pixels]
            %   merged_colors     M-by-1 resolved color labels

            if isempty(centroids)
                merged_centroids = centroids;
                merged_colors = colors;
                return;
            end

            centroid_count = size(centroids, 1);
            used = false(centroid_count, 1);

            merged_centroids = zeros(centroid_count, 2);
            merged_colors = strings(centroid_count, 1);
            merged_count = 0;

            for centroid_index = 1:centroid_count
                if used(centroid_index)
                    continue;
                end

                centroid_difference = centroids - centroids(centroid_index, :);
                centroid_distance = sqrt(sum(centroid_difference .^ 2, 2));

                cluster_indices = find(centroid_distance <= merge_distance & ~used);
                used(cluster_indices) = true;

                merged_count = merged_count + 1;
                merged_centroid = mean(centroids(cluster_indices, :), 1);
                cluster_colors = colors(cluster_indices);

                if all(cluster_colors == cluster_colors(1))
                    merged_color = cluster_colors(1);
                else
                    merged_color = self.classify_centroid_color(image, merged_centroid);
                end

                merged_centroids(merged_count, :) = merged_centroid;
                merged_colors(merged_count) = merged_color;
            end

            merged_centroids = merged_centroids(1:merged_count, :);
            merged_colors = merged_colors(1:merged_count);
        end

        function color_name = classify_centroid_color(~, image, centroid)
            %CLASSIFY_CENTROID_COLOR Resolve an ambiguous detection in HSV.
            %
            % Samples a small image patch around the merged centroid and uses
            % median hue and saturation to reduce sensitivity to pixel noise.
            %
            % Inputs:
            %   image       RGB camera image
            %   centroid    [u, v] image centroid [pixels]
            %
            % Output:
            %   color_name  Resolved color label

            patch_radius = 6;

            image_height = size(image, 1);
            image_width = size(image, 2);

            center_u = round(centroid(1));
            center_v = round(centroid(2));

            u_min = max(1, center_u - patch_radius);
            u_max = min(image_width, center_u + patch_radius);
            v_min = max(1, center_v - patch_radius);
            v_max = min(image_height, center_v + patch_radius);

            patch = image(v_min:v_max, u_min:u_max, :);
            hsv_patch = rgb2hsv(patch);

            hue = median(hsv_patch(:, :, 1), 'all') * 360;
            saturation = median(hsv_patch(:, :, 2), 'all');

            if saturation < 0.22
                color_name = "grey";
            elseif hue < 23 || hue >= 345
                color_name = "red";
            elseif hue < 40
                color_name = "orange";
            elseif hue < 80
                color_name = "yellow";
            elseif hue < 190
                color_name = "green";
            else
                color_name = "grey";
            end
        end

        function marker_color = get_plot_color(~, color_name)
            %GET_PLOT_COLOR Return the debug-plot RGB color for a class.
            %
            % Input:
            %   color_name    Ball color label
            %
            % Output:
            %   marker_color  MATLAB RGB plotting color

            switch color_name
                case "green"
                    marker_color = [0, 0.70, 0];
                case "red"
                    marker_color = [1, 0, 0];
                case "orange"
                    marker_color = [1, 0.50, 0];
                case "yellow"
                    marker_color = [1, 0.85, 0];
                case "grey"
                    marker_color = [0.55, 0.55, 0.55];
                otherwise
                    marker_color = [1, 1, 1];
            end
        end
    end
end