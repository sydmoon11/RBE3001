clear;
clc;
close all;

%% RBE 3001 - Pre-Lab 4
% Simulate task-space trajectory generation using Lab 2 vertices.

%% Define Triangle Vertices in Joint Space

vertex_q = [
    0,  20, -45, -45;
    0,  10,  10,  10;
    0, -20,  45,  45
];

%% Create Figure Output Folder

script_path = mfilename('fullpath');
script_dir = fileparts(script_path);
figures_dir = fullfile(script_dir, 'figures');

if ~isfolder(figures_dir)
    mkdir(figures_dir);
end

%% Run Digital Twin Simulation

SIM_task2joint(vertex_q);

%% Save Generated Figures

figure_handles = findall(groot, 'Type', 'figure');

for figure_index = 1:numel(figure_handles)
    current_figure = figure_handles(figure_index);
    figure_name = string(current_figure.Name);

    if contains(figure_name, 'Task-Space', 'IgnoreCase', true)
        figure_path = fullfile(figures_dir, 'prelab4_task_space.png');
        exportgraphics(current_figure, figure_path, 'Resolution', 300);

    elseif contains(figure_name, 'Joint-Space', 'IgnoreCase', true)
        figure_path = fullfile(figures_dir, 'prelab4_joint_space.png');
        exportgraphics(current_figure, figure_path, 'Resolution', 300);
    end
end

fprintf('Pre-Lab 4 figures saved to:\n%s\n', figures_dir);