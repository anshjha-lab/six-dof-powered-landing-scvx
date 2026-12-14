function [rocketTransform, plume, plumeShape] = rocket3dModel(ax)
%ROCKET3DMODEL Draw an original procedural rocket in the body frame.
% Local +x points toward the nose. No third-party model file is required.
    rocketTransform = hgtransform(ax);
    meshFile = fullfile(fileparts(mfilename('fullpath')), 'rocket_model.mat');
    if isfile(meshFile)
        model = load(meshFile, 'vertices', 'faces', 'faceColors');
        patch('Faces',model.faces,'Vertices',model.vertices, ...
            'FaceVertexCData',model.faceColors,'Parent',rocketTransform, ...
            'FaceColor','flat','EdgeColor','none','FaceLighting','gouraud');
    else
    addStage(rocketTransform,-14,14,3.1,[.78 .82 .88]);
    addStage(rocketTransform,0,12,2.45,[.88 .90 .92]);
    addStage(rocketTransform,12,10,1.8,[.78 .82 .88]);
    addNose(rocketTransform,22,7,1.8,[.88 .90 .92]);
    addBand(rocketTransform,-1.2,.45,3.18,[.88 .20 .12]);
    addBand(rocketTransform,11.4,.45,2.52,[.88 .20 .12]);
    end

    % Illustrative plume dimensions; its base follows the modeled thrust.
    plumeShape.nozzle = [-14; 0; 0];
    plumeShape.radius = 3.5 * 42/111;
    plumeShape.maxLength = 30 * 42/111;
    plumeShape.angle = linspace(0,2*pi,25);
    [Yp, Zp, Xp] = cylinder([plumeShape.radius 0],24);
    Xp = plumeShape.nozzle(1) - plumeShape.maxLength*Xp;
    plume = surf(Xp, Yp, Zp, 'Parent', rocketTransform, ...
        'FaceColor', [1 0.45 0.08], 'FaceAlpha', 0.65, ...
        'EdgeColor', 'none');
end

function addStage(parent,x0,length,radius,color)
    [y,z,x] = cylinder(radius,24);
    x = x0 + length*x;
    surf(x,y,z,'Parent',parent, ...
        'FaceColor',color,'EdgeColor','none','FaceLighting','gouraud');
end

function addNose(parent,x0,length,radius,color)
    [y,z,x] = cylinder([radius 0],24);
    x = x0 + length*x;
    surf(x,y,z,'Parent',parent, ...
        'FaceColor',color,'EdgeColor','none','FaceLighting','gouraud');
end

function addBand(parent,x0,width,radius,color)
    [y,z,x] = cylinder(radius,24);
    x = x0 + width*x;
    surf(x,y,z,'Parent',parent, ...
        'FaceColor',color,'EdgeColor','none','FaceLighting','gouraud');
end
