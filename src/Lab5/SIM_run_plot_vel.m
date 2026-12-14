clear;
clc;
close all;

%% RBE 3001 - Pre-Lab 5 using lab 4 vertices

%% Define Triangle Vertices in Joint Space

vertex_q = [
     0,  20, -45, -45;
     0,  20,  20,  10;
     0, -12,  45,  45
];

%% Run Digital Twin Simulation

SIM_plot_vel();

%% Save Pre-Lab 5 Figures

script_folder = fileparts(mfilename('fullpath'));
figure_folder = fullfile(script_folder, 'figures', 'prelab5');

save_all_figures(figure_folder, 'prelab5_velocity');