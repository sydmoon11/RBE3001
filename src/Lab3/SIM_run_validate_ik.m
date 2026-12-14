clear;
clc;
close all;


%% Run IK Validation

SIM_validate_ik();

drawnow;


%% Save Figures

script_folder = fileparts(mfilename('fullpath'));
figure_folder = fullfile(script_folder, 'prelab_figures');

save_all_figures(figure_folder, 'pre_lab3_figure');