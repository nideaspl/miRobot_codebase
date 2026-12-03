function task1_teach_peter_corke()
% Open the Peter Corke Toolbox joint teaching interface.



if ~(exist('SerialLink','class')==8 || exist('SerialLink','file')==2)
    error('Task1:PeterCorkeToolboxMissing', ...
        ['Peter Corke Robotics Toolbox is not on the MATLAB path. ' ...
         'Install/add it first, or run task1_teach_mathworks instead.']);
end

[~,~,model]=build_mirobot_mdh(67,"hardware");
links=cell(1,6);
useRevoluteMdh=exist('RevoluteMDH','class')==8 || ...
    exist('RevoluteMDH','file')==2;
% Translate the model's MDH rows and limits into Toolbox links.
for joint=1:6
    a=model.mdh(joint,1); alpha=model.mdh(joint,2);
    d=model.mdh(joint,3); offset=model.mdh(joint,4);
    limits=model.jointLimits(joint,:);
    if useRevoluteMdh
        links{joint}=RevoluteMDH('a',a,'alpha',alpha,'d',d, ...
            'offset',offset,'qlim',limits);
    else

        links{joint}=Link([0 d a alpha 0 offset],'modified');
        links{joint}.qlim=limits;
    end
end

% RTB attaches its controls to the axes' direct parent.
teachFigure = figure('Name','Group 11 Mirobot - Peter Corke Toolbox', ...
    'NumberTitle','off','WindowStyle','normal','Color','w');
teachAxes = axes('Parent',teachFigure);
teachFigure.CurrentAxes = teachAxes;

% RTB identifies plotted robots by name, including those in other windows.
robotName = sprintf('Group 11 Mirobot - Corke %d',teachFigure.Number);
robot=SerialLink([links{:}],'name',robotName);
toolTransform=eye(4); toolTransform(3,4)=0.067;
robot.tool=toolTransform;
workspace=[-0.20 0.45 -0.35 0.35 -0.02 0.52];




robot.teach(zeros(1,6),'workspace',workspace,'scale',0.7);
end
