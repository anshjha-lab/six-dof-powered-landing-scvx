function [rocketTransform, plume, plumeShape] = rocket3dModel(ax)
%ROCKET3DMODEL Draw the colored Saturn V once in the rocket body frame.
% Local +x points toward the nose. The animation updates rocketTransform.
    meshFile = fullfile(fileparts(mfilename('fullpath')), 'saturnVModel.mat');
    model = load(meshFile, 'vertices', 'faces', 'faceColors');

    rocketTransform = hgtransform(ax);
    patch('Faces',model.faces,'Vertices',model.vertices, ...
        'FaceVertexCData',model.faceColors,'Parent',rocketTransform, ...
        'FaceColor','flat','EdgeColor','none', ...
        'FaceLighting','gouraud');

    % Plume dimensions are illustrative; its base follows the modeled thrust.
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
