function save_all_figures(output_folder, file_prefix, resolution)
%SAVE_ALL_FIGURES Save all open MATLAB figures as PNG and FIG files.

    %% Default Settings

    if nargin < 1 || isempty(output_folder)
        output_folder = fullfile(pwd, 'figures');
    end

    if nargin < 2 || isempty(file_prefix)
        file_prefix = 'figure';
    end

    if nargin < 3 || isempty(resolution)
        resolution = 300;
    end


    %% Create Output Folder

    if ~exist(output_folder, 'dir')
        mkdir(output_folder);
    end


    %% Find Open Figures

    figure_handles = findall(groot, 'Type', 'figure');

    if isempty(figure_handles)
        fprintf('No open figures found.\n');
        return;
    end


    %% Sort Figures by Figure Number

    figure_numbers = arrayfun(@(fig) fig.Number, figure_handles);

    [~, sort_indices] = sort(figure_numbers);

    figure_handles = figure_handles(sort_indices);


    %% Save Figures

    for figure_index = 1:numel(figure_handles)

        current_figure = figure_handles(figure_index);

        png_name = sprintf('%s_%02d.png', file_prefix, figure_index);
        fig_name = sprintf('%s_%02d.fig', file_prefix, figure_index);

        png_path = fullfile(output_folder, png_name);
        fig_path = fullfile(output_folder, fig_name);

        exportgraphics(current_figure, png_path, 'Resolution', resolution);
        savefig(current_figure, fig_path);

        fprintf('Saved PNG: %s\n', png_path);
        fprintf('Saved FIG: %s\n', fig_path);

    end


    %% Complete

    fprintf('\nSaved %d figures to:\n', numel(figure_handles));
    fprintf('%s\n', output_folder);

end


%Universal figure saver I should have added this a long time ago...
