function task1_teach_peter_corke()
%TASK1_TEACH_PETER_CORKE Peter Corke Robotics Toolbox teach pendant.
% This optional version requires the third-party Robotics Toolbox for
% MATLAB. Use task1_teach_mathworks for the assessed coursework version.
if ~(exist('SerialLink','class')==8 || exist('SerialLink','file')==2)
    error('Task1:PeterCorkeToolboxMissing', ...
        ['Peter Corke Robotics Toolbox is not on the MATLAB path. ' ...
         'Install/add it first, or run task1_teach_mathworks instead.']);
end

[~,~,model]=build_mirobot_mdh(67,"drawn_physical_v2");
links=cell(1,6);
useRevoluteMdh=exist('RevoluteMDH','class')==8 || ...
    exist('RevoluteMDH','file')==2;
for joint=1:6
    a=model.mdh(joint,1); alpha=model.mdh(joint,2);
    d=model.mdh(joint,3); offset=model.mdh(joint,4);
    limits=model.jointLimits(joint,:);
    if useRevoluteMdh
        links{joint}=RevoluteMDH('a',a,'alpha',alpha,'d',d, ...
            'offset',offset,'qlim',limits);
    else
        % Compatibility with older Robotics Toolbox releases.
        links{joint}=Link([0 d a alpha 0 offset],'modified');
        links{joint}.qlim=limits;
    end
end

robot=SerialLink([links{:}],'name','Group 11 Mirobot');
toolTransform=eye(4); toolTransform(3,4)=0.067;
robot.tool=toolTransform;
workspace=[-0.20 0.45 -0.35 0.35 -0.02 0.52];

% SerialLink.teach provides the joint sliders and live Cartesian pose panel
% shown in the reference image. Joint values start at physical home q = 0;
% the fixed mDH offsets are stored in each link's offset property.
robot.teach(zeros(1,6),'workspace',workspace,'scale',0.7);
end
