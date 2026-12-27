function plot_region(pgon_memory)
%PLOT_REGION Render pgon_memory with depth-colored waterway and colorbar.

    hold on;

    % --- 1. Land (background) ---
    idx = find(strcmp({pgon_memory.name}, 'lndare'), 1);
    if ~isempty(idx)
        geom = pgon_memory(idx);
        if ~isempty(geom.polygons.Vertices)
            plot(geom.polygons, 'FaceColor', [0.85, 0.65, 0.41], 'EdgeColor', 'none');
        end
    end

    % --- 2. Depare (depth-colored water, on top of land) ---
    idx = find(strcmp({pgon_memory.name}, 'depare'), 1);
    depthRange = [0 1];
    hasDepare = false;
    if ~isempty(idx)
        geom = pgon_memory(idx);
        if isfield(geom, 'info') && ~isempty(geom.info)
            hasDepare = true;
            info_data = geom.info;
            nPoly = numel(info_data);
            depths = maps.charted_depth(info_data).';

            validDepths = depths(~isnan(depths));
            if isempty(validDepths)
                minD = 0;
                maxD = 1;
            else
                minD = min(validDepths);
                maxD = max(max(validDepths), 1);
            end
            if ~(maxD > minD)
                % If all depths are the same, make a small range around that value for color mapping.
                minD = maxD - max(0.5, abs(maxD) * 0.05);
            end
            depthRange = [minD, maxD];

            vertCells = cell(1, nPoly);
            colorCells = cell(1, nPoly);
            nFaces = 0;
            for i = 1:nPoly
                c = depthColor(depths(i), minD, maxD);
                px = info_data(i).X;
                py = info_data(i).Y;
                nanMask = isnan(px) | isnan(py);
                nanIdx = [0, find(nanMask), numel(px)+1];
                for s = 1:(numel(nanIdx)-1)
                    si = nanIdx(s)+1;
                    ei = nanIdx(s+1)-1;
                    if ei - si + 1 >= 3
                        nFaces = nFaces + 1;
                        vertCells{nFaces} = [px(si:ei)', py(si:ei)'];
                        colorCells{nFaces} = c;
                    end
                end
            end

            if nFaces > 0
                vertCells = vertCells(1:nFaces);
                colorCells = colorCells(1:nFaces);
                faceLens = double(cellfun(@(x) size(x,1), vertCells));

                % Group faces by their vertex count to reduce the number of
                % patch objects created, which improves rendering performance.
                bucket = max(2, ceil(log2(faceLens)));
                for b = reshape(unique(bucket), 1, [])
                    sel = find(bucket == b);
                    lens_b = faceLens(sel);
                    Vb = vertcat(vertCells{sel});
                    Cb = vertcat(colorCells{sel});
                    Fb = NaN(numel(sel), max(lens_b));
                    offset = 0;
                    for k = 1:numel(sel)
                        n = lens_b(k);
                        Fb(k, 1:n) = (offset+1):(offset+n);
                        offset = offset + n;
                    end
                    patch('Faces', Fb, 'Vertices', Vb, ...
                        'FaceVertexCData', Cb, ...
                        'FaceColor', 'flat', 'EdgeColor', 'none');
                end
            end
        end
    end

    % --- 3. Bridge ---
    idx = find(strcmp({pgon_memory.name}, 'bridge'), 1);
    if ~isempty(idx)
        geom = pgon_memory(idx);
        if ~isempty(geom.polygons.Vertices)
            plot(geom.polygons, 'FaceColor', [0.75 0.75 0.75], 'FaceAlpha', 0.3);
        end
    end

    % --- 4. Wtwaxs ---
    idx = find(strcmp({pgon_memory.name}, 'wtwaxs'), 1);
    if ~isempty(idx)
        geom = pgon_memory(idx);
        if ~isempty(geom.lines)
            line(geom.lines(1,:), geom.lines(2,:), 'LineStyle', '--', 'LineWidth', 1);
        end
    end

    % --- 5. Notmrk ---
    idx = find(strcmp({pgon_memory.name}, 'notmrk'), 1);
    if ~isempty(idx)
        geom = pgon_memory(idx);
        if ~isempty(geom.points)
            scatter(geom.points(1,:), geom.points(2,:), 5, ...
                'MarkerEdgeColor', [0 .5 .5], 'MarkerFaceColor', [0 .7 .7], 'LineWidth', 1.5);
        end
    end

    % --- Depth colorbar ---
    if hasDepare
        nSteps = 256;
        cmap = zeros(nSteps, 3);
        for k = 1:nSteps
            dv = depthRange(1) + (k-1)/(nSteps-1) * (depthRange(2) - depthRange(1));
            cmap(k,:) = depthColor(dv, depthRange(1), depthRange(2));
        end
        colormap(gca, cmap);
        clim(depthRange);
        cb = colorbar;
        cb.Label.String = 'Depth (m)';
    end

    title('Use the Pan, Zoom-in, and Zoom-out buttons to browse the map');
    hold off;
end

function c = depthColor(dv, ~, maxD)
    if isnan(dv)
        c = [0.5, 0.5, 0.5];
    elseif dv < 0
        c = [0.85, 0.65, 0.13];
    else
        t = dv / (maxD + eps);
        c = [0.65*(1-t), 0.85 - 0.45*t, 0.95 - 0.15*t];
    end
end
