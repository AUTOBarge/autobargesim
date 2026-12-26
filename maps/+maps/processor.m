classdef processor

    % ClassName: maps.processor
    %
    % Descirption:
    %   PROCESSOR Class for processing and visualizing shapefiles
    %   This class reads, processes, and plots shapefiles from a specified folder.
    %   It can handle points, lines, and polygons, organizing them by desired names.
    %
    % Properties:
    %   - folder: Folder containing the shapefiles
    %   - files: List of shapefiles in the folder
    %   - desirename: Desired names for categorizing the shapefiles
    %   - pgon_memory: Memory structure storing processed geometries
    %
    % Author:
    %   Zhongbi Luo
    %
    % Date:
    %   2024-05-26
    %
    % Version:
    %   1.0  
    properties
        folder       
        files        
        desirename   
        pgon_memory  
    end
    
    
    methods
      function obj = processor(desirename, folder)
            if nargin > 0
                obj.desirename = desirename;
                obj.folder = folder;
                obj.files = dir(fullfile(folder, '*.shp'));

                matFilePath = fullfile(folder, 'processed_data.mat');
                if isfile(matFilePath)
                    loadedData = load(matFilePath);
                    matFileNames = {loadedData.files.name};
                    currentFileNames = {obj.files.name};
                    if isequal(sort(matFileNames), sort(currentFileNames)) && ...
                       isequal(loadedData.folder, folder) && ...
                       isequal(loadedData.desirename, desirename)
                        obj.pgon_memory = loadedData.pgon_memory;
                        disp('Loaded data from existing mat file.');
                    else
                        obj.pgon_memory = obj.set(desirename, obj.files, folder);
                        files = obj.files;
                        pgon_memory = obj.pgon_memory;
                        save(matFilePath, 'pgon_memory', 'files', 'folder', 'desirename');
                        disp('Processed files and saved data to mat file.');
                    end
                else
                    obj.pgon_memory = obj.set(desirename, obj.files, folder);
                    files = obj.files;
                    pgon_memory = obj.pgon_memory;
                    save(matFilePath, 'pgon_memory', 'files', 'folder', 'desirename');
                    disp('Processed files and saved data to mat file.');
                end
            else
                disp('No input arguments provided.');
            end
        end
        
        function pgon_memory = set(~, desirename, files, folder)
            % set method
            numDesireNames = numel(desirename); % Obtain the number of desiremane files
            pgon_memory = struct('name', cell(numDesireNames, 1), 'points', cell(numDesireNames, 1), 'lines', cell(numDesireNames, 1), 'polygons', cell(numDesireNames, 1)); % 初始化结构体数组
            
            for idx = 1:numDesireNames
                result = maps.processor.shape_multi(desirename, files, folder, desirename(idx));
                % store desirename
                pgon_memory(idx).name = desirename{idx};
                % Assuming maps.shape_multi also returns a struct, we assign each field of this struct to pgon_memory
                pgon_memory(idx).points = result.points;
                pgon_memory(idx).lines = result.lines;
                pgon_memory(idx).polygons = result.polygons;
                pgon_memory(idx).info = result.info;
            end
        end
        
        function plot(obj)
            % plot method
            for idx = 1:length(obj.pgon_memory)
                maps.processor.plotGeometries(obj.pgon_memory(idx));
                title('Use the Pan, Zoom-in, and Zoom-out buttons to browse the map')
            end
        end
        end

        methods (Access = private, Static)
            function result = shape_multi(~, files, folder, desirename_char)
                  result = struct('points', [], 'lines', [], 'polygons', polyshape(), 'info', []);
                  if isempty(files)
                      return
                  end
                  target = char(desirename_char);
                  matchedFiles = {};
                  for i = 1:length(files)
                      [~, name, ~] = fileparts(files(i).name);
                      if contains(name, target)
                          matchedFiles{end+1} = fullfile(folder, files(i).name); 
                      end
                  end
                  if ~isempty(matchedFiles)
                      result = maps.processor.shapecompute_multi(matchedFiles, target);
                  end
        end

        function memory = shapecompute_multi(A, categoryName)
            memory.points = [];
            memory.lines = [];
            memory.polygons = polyshape();
            memory.info = [];
            all_X = {};
            all_Y = {};
            isDepare = strcmp(categoryName, 'depare');
            isWtwaxs = strcmp(categoryName, 'wtwaxs');
            infoCells = {};
            infoIdx = 0;

            for i = 1:length(A)
                mapdata = shaperead(char(A(1, i)));
                n_mapdata = length(mapdata);
                if n_mapdata == 0
                    continue
                end

                geomType = mapdata(1).Geometry;

                if strcmp(geomType, 'Point')
                    X = cell(1, n_mapdata);
                    Y = cell(1, n_mapdata);
                    for nn = 1:n_mapdata
                        X{nn} = mapdata(nn).X;
                        Y{nn} = mapdata(nn).Y;
                    end
                    memory.points = [memory.points, [cell2mat(X); cell2mat(Y)]];
                elseif strcmp(geomType, 'Line')
                    X = cell(1, n_mapdata);
                    Y = cell(1, n_mapdata);
                    for nn = 1:n_mapdata
                        X{nn} = mapdata(nn).X;
                        Y{nn} = mapdata(nn).Y;
                    end
                    if isWtwaxs
                        fullSourceFile = char(A(1, i));
                        sourceFile = regexp(fullSourceFile, '(?<=output_)(\w+)(?=_wtwaxs)', 'match', 'once');
                        for nn = 1:n_mapdata
                            infoIdx = infoIdx + 1;
                            infoCells{infoIdx} = struct('X', mapdata(nn).X, 'Y', mapdata(nn).Y, 'sourceFile', sourceFile); 
                        end
                    end
                    memory.lines = [memory.lines, [cell2mat(X); cell2mat(Y)]];
                elseif strcmp(geomType, 'Polygon')
                    if isDepare
                        fullSourceFile = char(A(1, i));
                        sourceFile = regexp(fullSourceFile, '(?<=output_)(\w+)(?=_depare)', 'match', 'once');
                        hasSouacc = isfield(mapdata, 'SOUACC');
                        hasVerdat = isfield(mapdata, 'VERDAT');
                        hasDrval1 = isfield(mapdata, 'DRVAL1');
                        hasDrval2 = isfield(mapdata, 'DRVAL2');
                    end
                    for i1 = 1:n_mapdata
                        px = mapdata(i1).X;
                        py = mapdata(i1).Y;
                        if isDepare
                            if hasSouacc, souacc = mapdata(i1).SOUACC; else, souacc = NaN; end
                            if hasVerdat, verdat = mapdata(i1).VERDAT; else, verdat = NaN; end
                            if hasDrval1, drval1 = mapdata(i1).DRVAL1; else, drval1 = NaN; end
                            if hasDrval2, drval2 = mapdata(i1).DRVAL2; else, drval2 = NaN; end
                            infoIdx = infoIdx + 1;
                            infoCells{infoIdx} = struct('X', px, 'Y', py, 'sourceFile', sourceFile, ...
                                'SOUACC', souacc, 'VERDAT', verdat, ...
                                'DRVAL1', drval1, 'DRVAL2', drval2, ...
                                'boundingbox', mapdata(i1).BoundingBox); 
                        end
                        all_X{end+1} = px; 
                        all_Y{end+1} = py; 
                    end
                end
            end
            if infoIdx > 0
                memory.info = [infoCells{:}];
            end
            if ~isempty(all_X)
                combined_X = cell2mat(all_X);
                combined_Y = cell2mat(all_Y);
                warning('off', 'MATLAB:polyshape:repairedBySimplify');
                warning('off', 'MATLAB:polyshape:boundary3Points');
                % Create a polyshape object with the combined X and Y coordinates, simplifying if it's a depare category
                memory.polygons = polyshape(combined_X, combined_Y, 'Simplify', isDepare);
                warning('on', 'MATLAB:polyshape:repairedBySimplify');
                warning('on', 'MATLAB:polyshape:boundary3Points');
            end
        end

            function plotGeometries(geom)
                colorMap = containers.Map({'depare', 'bridge', 'wtwaxs', 'lndare'}, ...
                                      {[0.12, 0.56, 1.0], 'none', [0.75, 0.75, 0.75], [0.85, 0.65, 0.41]});
                axis auto;
                hold on;
                category = geom.name;

    if strcmp(category, 'depare') && isfield(geom, 'info') && ~isempty(geom.info)
        info_data = geom.info;
        nPoly = numel(info_data);
        depths = maps.charted_depth(info_data).';
        validDepths = depths(~isnan(depths));
        if ~isempty(validDepths)
            max_depth = max(validDepths);
        else
            max_depth = 1;
        end
        min_depth = 0;
        colors = zeros(nPoly, 3);
        for i = 1:nPoly
            dv = depths(i);
            if isnan(dv)
                colors(i,:) = [0.5, 0.5, 0.5];
            elseif dv < 0
                colors(i,:) = [0.85, 0.65, 0.13];
            else
                nd = (dv - min_depth) / (max_depth - min_depth + eps);
                colors(i,:) = [0, 1 - nd, 1];
            end
        end
        [uniqueColors, ~, colorIdx] = unique(round(colors, 4), 'rows');
        for ci = 1:size(uniqueColors, 1)
            polyIndices = find(colorIdx == ci);
            % Plot each polygon with its unique color
            for pi = 1:numel(polyIndices)
                k = polyIndices(pi);
                px = info_data(k).X;
                py = info_data(k).Y;
                good = ~isnan(px) & ~isnan(py);
                if nnz(good) < 3
                    continue;
                end
                patch(px(good), py(good), uniqueColors(ci,:), 'EdgeColor', 'none');
            end
        end
    elseif isfield(geom, 'polygons') && ~isempty(geom.polygons.Vertices)
        if isKey(colorMap, category)
            if strcmp(category, 'bridge')
                plot(geom.polygons, 'FaceColor', [0.75, 0.75, 0.75], 'FaceAlpha', 0.3);
            else
                plot(geom.polygons, 'FaceColor', colorMap(category));
            end
        else
            plot(geom.polygons);
        end
    end
            
            if isfield(geom, 'lines') && ~isempty(geom.lines)
                line_pl = line(geom.lines(1, :), geom.lines(2, :));
                line_pl.LineStyle = '--';
                line_pl.LineWidth = 1;
            end
        
            if isfield(geom, 'points') && ~isempty(geom.points)
                sz = 5;
                scatter(geom.points(1, :), geom.points(2, :), sz, 'MarkerEdgeColor', [0 .5 .5], ...
                    'MarkerFaceColor', [0 .7 .7], 'LineWidth', 1.5);
            end
            hold off;
                end
    end
           
end