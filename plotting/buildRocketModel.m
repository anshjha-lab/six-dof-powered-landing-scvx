function buildRocketModel(jsonFile)
%BUILDROCKETMODEL Import the mesh exported by plotting/export_rocket_mesh.py.
% The mesh uses body +X toward the nose, with the nozzle at X = -14.
    model = jsondecode(fileread(jsonFile));
    vertices = model.vertices;
    faces = model.faces;
    faceColors = model.faceColors;
    if isvector(faces), faces = reshape(faces,1,[]); end
    if isvector(faceColors), faceColors = reshape(faceColors,1,[]); end
    assert(size(vertices,2)==3 && all(isfinite(vertices),'all'));
    assert(size(faces,2)==3 && all(faces>=1 & faces<=size(vertices,1),'all'));
    assert(all(faces==fix(faces),'all'));
    assert(isequal(size(faceColors),[size(faces,1),3]));
    assert(all(isfinite(faceColors) & faceColors>=0 & faceColors<=1,'all'));
    output = fullfile(fileparts(mfilename('fullpath')), 'rocket_model.mat');
    save(output,'vertices','faces','faceColors');
    fprintf('Wrote %s: %d vertices and %d triangles.\n',output,size(vertices,1),size(faces,1));
end
