function pgon_memory = load_region(desirename, folder, bbox)
%LOAD_REGION Load and process shapefiles, filtered to tiles overlapping bbox.
%   pgon_memory = maps.load_region(desirename, folder, bbox)
%   bbox = [lonMin latMin; lonMax latMax]  (optional)

    files = dir(fullfile(folder, '*.shp'));
    if nargin < 3; bbox = []; end

    thisFile = dir([mfilename('fullpath') '.m']);
    cacheKey = sprintf('v%d:%.6f#', thisFile.bytes, thisFile.datenum);
    cacheKey = [cacheKey strjoin(cellstr(string(desirename)), '|')];
    cacheKey = [cacheKey '#' sprintf('%.8f,', bbox(:).')];
    for i = 1:numel(files)
        cacheKey = [cacheKey sprintf('%s:%d:%.6f|', files(i).name, files(i).bytes, files(i).datenum)]; %#ok<AGROW>
    end
    cacheFile = fullfile(folder, sprintf('region_cache_%s.mat', local_key_hash(cacheKey)));
    if isfile(cacheFile)
        cached = load(cacheFile, 'pgon_memory');
        pgon_memory = cached.pgon_memory;
        fprintf('Region cache: hit (%s)\n', cacheFile);
        return;
    end

    % --- Tile-level bbox filtering ---
    if nargin >= 3 && ~isempty(bbox)
        nFiles = length(files);
        tileNames = cell(1, nFiles);
        for i = 1:nFiles
            parts = strsplit(files(i).name, '_');
            if length(parts) >= 3
                tileNames{i} = parts{2};
            else
                tileNames{i} = '';
            end
        end
        uniqueTiles = unique(tileNames(~cellfun(@isempty, tileNames)));
        keepTiles = {};
        for t = 1:length(uniqueTiles)
            tile = uniqueTiles{t};
            fidx = find(strcmp(tileNames, tile));
            tb = [inf, inf; -inf, -inf];
            for k = 1:numel(fidx)
                bi = shapeinfo(fullfile(folder, files(fidx(k)).name)).BoundingBox;
                tb(1,:) = min(tb(1,:), bi(1,:));
                tb(2,:) = max(tb(2,:), bi(2,:));
            end
            if tb(2,1) >= bbox(1,1) && tb(1,1) <= bbox(2,1) && ...
               tb(2,2) >= bbox(1,2) && tb(1,2) <= bbox(2,2)
                keepTiles{end+1} = tile; 
            end
        end
        keep = false(1, nFiles);
        for i = 1:nFiles
            keep(i) = any(strcmp(tileNames{i}, keepTiles));
        end
        if any(keep)
            files = files(keep);
            fprintf('Tile filter: %d/%d tiles selected\n', length(keepTiles), length(uniqueTiles));
        else
            fprintf('Tile filter: no tiles overlap bbox, loading all.\n');
        end
    end

    % --- Process shapefiles per category ---
    numCats = numel(desirename);
    pgon_memory = struct('name', cell(numCats, 1), 'points', cell(numCats, 1), ...
                         'lines', cell(numCats, 1), 'polygons', cell(numCats, 1), ...
                         'info', cell(numCats, 1));

    warning('off', 'MATLAB:polyshape:repairedBySimplify');
    warning('off', 'MATLAB:polyshape:boundary3Points');
    warning('off', 'MATLAB:polyshape:boolOperationFailed');

    for ci = 1:numCats
        catName = char(desirename(ci));
        pgon_memory(ci).name = catName;
        pgon_memory(ci).points = [];
        pgon_memory(ci).lines = [];
        pgon_memory(ci).polygons = polyshape();
        pgon_memory(ci).info = [];

        matchedFiles = {};
        for i = 1:length(files)
            [~, fname, ~] = fileparts(files(i).name);
            if contains(fname, catName)
                matchedFiles{end+1} = fullfile(folder, files(i).name);
            end
        end

        if isempty(matchedFiles)
            continue
        end

        isDepare = strcmp(catName, 'depare');
        isWtwaxs = strcmp(catName, 'wtwaxs');
        hasBbox = nargin >= 3 && ~isempty(bbox);
        all_X = {};
        all_Y = {};
        infoCells = {};
        infoIdx = 0;

        for fi = 1:length(matchedFiles)
            mapdata = shaperead(char(matchedFiles(fi)));
            n_mapdata = length(mapdata);
            if n_mapdata == 0, continue; end

            geomType = mapdata(1).Geometry;

            if strcmp(geomType, 'Point')
                X = cell(1, n_mapdata);
                Y = cell(1, n_mapdata);
                for nn = 1:n_mapdata
                    X{nn} = mapdata(nn).X;
                    Y{nn} = mapdata(nn).Y;
                end
                pgon_memory(ci).points = [pgon_memory(ci).points, [cell2mat(X); cell2mat(Y)]];

            elseif strcmp(geomType, 'Line')
                X = cell(1, n_mapdata);
                Y = cell(1, n_mapdata);
                for nn = 1:n_mapdata
                    X{nn} = mapdata(nn).X;
                    Y{nn} = mapdata(nn).Y;
                end
                if isWtwaxs
                    srcFile = regexp(char(matchedFiles(fi)), '(?<=output_)(\w+)(?=_wtwaxs)', 'match', 'once');
                    for nn = 1:n_mapdata
                        infoIdx = infoIdx + 1;
                        infoCells{infoIdx} = struct('X', mapdata(nn).X, 'Y', mapdata(nn).Y, 'sourceFile', srcFile); 
                    end
                end
                pgon_memory(ci).lines = [pgon_memory(ci).lines, [cell2mat(X); cell2mat(Y)]];

            elseif strcmp(geomType, 'Polygon')
                if isDepare
                    srcFile = regexp(char(matchedFiles(fi)), '(?<=output_)(\w+)(?=_depare)', 'match', 'once');
                    hasSouacc = isfield(mapdata, 'SOUACC');
                    hasVerdat = isfield(mapdata, 'VERDAT');
                    hasDrval1 = isfield(mapdata, 'DRVAL1');
                    hasDrval2 = isfield(mapdata, 'DRVAL2');
                end
                for i1 = 1:n_mapdata
                    px = mapdata(i1).X;
                    py = mapdata(i1).Y;
                    % Skip polygons outside simBbox
                    if hasBbox
                        pb = mapdata(i1).BoundingBox;
                        if pb(2,1) < bbox(1,1) || pb(1,1) > bbox(2,1) || ...
                           pb(2,2) < bbox(1,2) || pb(1,2) > bbox(2,2)
                            continue;
                        end
                    end
                    if isDepare
                        souacc = NaN; verdat = NaN; drval1 = NaN; drval2 = NaN;
                        if hasSouacc, v = mapdata(i1).SOUACC; if isscalar(v), souacc = double(v); end; end
                        if hasVerdat, v = mapdata(i1).VERDAT; if isscalar(v), verdat = double(v); end; end
                        if hasDrval1, v = mapdata(i1).DRVAL1; if isscalar(v), drval1 = double(v); end; end
                        if hasDrval2, v = mapdata(i1).DRVAL2; if isscalar(v), drval2 = double(v); end; end
                        depth = NaN;
                        if ~isnan(drval1), depth = drval1;
                        elseif ~isnan(souacc), depth = souacc;
                        elseif ~isnan(verdat), depth = verdat;
                        end
                        if ~isnan(depth), souacc = depth; verdat = depth; end
                        infoIdx = infoIdx + 1;
                        infoCells{infoIdx} = struct('X', px, 'Y', py, 'sourceFile', srcFile, ...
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
            pgon_memory(ci).info = [infoCells{:}];
        end

        % For depare: build boundary polyshape from actual polygon edges
        if isDepare && ~isempty(all_X)
            combined_X = cell2mat(all_X);
            combined_Y = cell2mat(all_Y);
            nanIdx = [0, find(isnan(combined_X)), length(combined_X)+1];
            nRings = length(nanIdx) - 1;
            ringsX = cell(1, nRings);
            ringsY = cell(1, nRings);
            for r = 1:nRings
                rStart = nanIdx(r) + 1;
                rEnd = nanIdx(r+1) - 1;
                rx = combined_X(rStart:rEnd);
                ry = combined_Y(rStart:rEnd);
                if length(rx) < 3
                    continue
                end
                dup = [false, (diff(rx).^2 + diff(ry).^2) == 0];
                rx(dup) = [];
                ry(dup) = [];
                if length(rx) >= 3
                    ringsX{r} = [rx, NaN];
                    ringsY{r} = [ry, NaN];
                end
            end
            cleanX = [ringsX{:}];
            cleanY = [ringsY{:}];
            if ~isempty(cleanX)
                dep = polyshape(cleanX, cleanY, 'Simplify', true);
                if dep.NumRegions > 1
                    latc = mean(cleanY(~isnan(cleanY)));
                    seam = 0.05 / (111320 * max(cosd(latc), 0.1));
                    welded = polybuffer(polybuffer(dep, seam), -seam);
                    if welded.NumRegions < dep.NumRegions && ...
                       abs(area(welded) - area(dep)) <= 1e-4 * max(area(dep), eps)
                        dep = welded;
                    end
                end
                pgon_memory(ci).polygons = dep;
            end
        end

        % For non-depare polygon categories (bridge, lndare): build full polyshape
        if ~isempty(all_X) && ~isDepare
            combined_X = cell2mat(all_X);
            combined_Y = cell2mat(all_Y);
            nanIdx = [0, find(isnan(combined_X)), length(combined_X)+1];
            nRings = length(nanIdx) - 1;
            ringsX = cell(1, nRings);
            ringsY = cell(1, nRings);
            for r = 1:nRings
                rStart = nanIdx(r) + 1;
                rEnd = nanIdx(r+1) - 1;
                rx = combined_X(rStart:rEnd);
                ry = combined_Y(rStart:rEnd);
                if length(rx) < 3
                    continue
                end
                dup = [false, (diff(rx).^2 + diff(ry).^2) == 0];
                rx(dup) = [];
                ry(dup) = [];
                if length(rx) >= 3
                    ringsX{r} = [rx, NaN];
                    ringsY{r} = [ry, NaN];
                end
            end
            cleanX = [ringsX{:}];
            cleanY = [ringsY{:}];
            if ~isempty(cleanX)
                pgon_memory(ci).polygons = polyshape(cleanX, cleanY, 'Simplify', false);
            end
        end
    end

    warning('on', 'MATLAB:polyshape:repairedBySimplify');
    warning('on', 'MATLAB:polyshape:boundary3Points');
    warning('on', 'MATLAB:polyshape:boolOperationFailed');

    % A read-only or full map folder must not sink an otherwise good load.
    cacheStamp = sprintf('v%d:%.6f', thisFile.bytes, thisFile.datenum);
    try
        save(cacheFile, 'pgon_memory', 'cacheStamp', '-v7.3');
        local_prune_stale_caches(folder, cacheFile, cacheStamp);
    catch ME
        warning('maps:load_region:cacheWriteFailed', ...
            'Region cache not written (%s): %s', cacheFile, ME.message);
    end

end

function h = local_key_hash(s)
% djb2 over the key string, in double arithmetic (uint32 saturates in MATLAB).
    x = 5381;
    for k = 1:numel(s)
        x = mod(x * 33 + double(s(k)), 4294967296);
    end
    h = lower(dec2hex(x, 8));
end

function local_prune_stale_caches(folder, keepFile, stamp)
% Delete region caches left behind by a previous version of this loader
    d = dir(fullfile(folder, 'region_cache_*.mat'));
    for i = 1:numel(d)
        f = fullfile(folder, d(i).name);
        if strcmp(f, keepFile)
            continue
        end
        try
            vars = whos('-file', f);   % header only, no full read
            if any(strcmp({vars.name}, 'cacheStamp'))
                S = load(f, 'cacheStamp');
                if strcmp(S.cacheStamp, stamp)
                    continue           % same loader version, still reachable
                end
            end
            delete(f);
            fprintf('Region cache: pruned unreachable %s%s', d(i).name, newline);
        catch
            % Locked, read-only or unreadable: leave it alone.
        end
    end
end
