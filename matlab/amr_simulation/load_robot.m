% Load the MCT443 robot (new 250 x 250 chassis) into MATLAB and show it.
% Needs: Robotics System Toolbox. Run this file from inside this folder.
here  = fileparts(mfilename('fullpath'));
robot = importrobot(fullfile(here,'robot.urdf'), ...
                    'MeshPath', {fullfile(here,'meshes')}, ...
                    'DataFormat','row');
showdetails(robot)                 % list of links and joints
figure; show(robot, homeConfiguration(robot), 'Visuals','on', 'Collisions','off');
axis equal; view(135,20); title('MCT443 robot')
