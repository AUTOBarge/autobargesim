classdef planner
    % ClassName: maps.planner
    %
    % Description:
    % The planner class is used to generate paths within a polygon area.
    % This class includes functionalities to randomly generate start and
    % end points, build a graph, compute the best path and waypoints,
    % and plot. The Dijkstra graph used for shortest-path search is
    % weighted with a bank-clearance penalty so the optimiser prefers
    % wide-channel routes; after planning, each interior corner is
    % replaced with a circular arc of radius R_min tangent to the
    % adjacent segments so the controller is never given a corner the
    % vessel cannot physically execute (arcs that would cut a corner
    % over land are rejected and the original corner is kept);
    % finally, every waypoint on the resulting path is audited against
    % the fairway boundary and the user is warned when the planned
    % route runs the vessel within (B/2 + safety_margin) of the bank.
    %
    % Properties:
    %   - pgon_memory: Structure storing shp.file data
    %   - segments: Cell array of segment data
    %   - G: Weighted graph object representing the connectivity between segments
    %   - unique_coords: Matrix of unique coordinates of the nodes in graph G
    %   - edges: List of edges of the graph
    %   - edge_weights: Per-edge cost used by shortestpath (length plus
    %     bank-clearance penalty for waterway segments, length-only for
    %     synthetic connecting edges)
    %   - best_path: Best path node indices
    %   - path_depths: Depth information of the best path
    %   - path_points: Coordinate points of the best path
    %   - path_clearances: Bank clearance (m) at each row of path_points
    %   - given_point1: Start point coordinates
    %   - given_point2: End point coordinates
    %   - all_points: Collection of all segment coordinate points
    %   - polygon: Vertices of the depare (navigable area) polygon
    %   - polygon_land: Vertices of the lndare polygon
    %   - bank_anchor_lonlat: WGS84 anchor used for the metric conversion
    %   - bank_m_per_deg: Cached [m_per_deg_lon, m_per_deg_lat] at the anchor
    %   - bank_seg_starts_m / bank_seg_ends_m: Boundary edges (in metres,
    %     anchored on bank_anchor_lonlat) used by bank_clearance
    %   - depare_polyshape: Cached polyshape(obj.polygon), used by the
    %     arc smoother to reject any arc that would leave the navigable
    %     area (cut a corner over land)
    %   - vessel_beam: Vessel beam B in metres, used for the audit threshold
    %   - safety_margin_m: Extra clearance margin in metres added to B/2
    %   - k_bank: Bank-clearance weight in the Dijkstra edge cost
    %     (w = length_m + k_bank * length_m / max(eps, min_clearance_m));
    %     larger values bias the planner more strongly toward
    %     wide-channel routes
    %   - R_min: Minimum turning radius (m) for the corner arc smoother;
    %     default 150 m, =~ 4 x ship length); set to 0 to disable corner smoothing
    %
    % Constructor:
    %   planner(pgon_memory) uses default vessel_beam = 5.05 m,
    %   safety_margin_m = 5 m, k_bank = 30, R_min = 150 m. To override,
    %   pass name-value pairs, e.g.:
    %     planner(pgon_memory, 'VesselBeam', 9.5, 'SafetyMargin', 6, ...
    %                          'KBank', 35, 'RMin', 200)
    %
    % Author:
    %   Zhongbi Luo
    %
    % Updated by:
    %   Abhishek Dhyani
    %
    % Date:
    %   2026-05-08
    %
    % Version:
    %   1.1


    properties
        pgon_memory
        segments
        G
        unique_coords
        edges
        edge_weights
        best_path
        path_points
        path_depths
        path_clearances
        given_point1
        given_point2
        all_points
        polygon
        polygon_land
        bank_anchor_lonlat
        bank_m_per_deg
        bank_seg_starts_m
        bank_seg_ends_m
        depare_polyshape
        nav_polygon        % depare vertices decimated ~5:1, for navigability screening only
        depare_X
        depare_Y
        depare_info_polys
        depare_bbox_mat
        depare_grid
        depare_grid_origin
        depare_grid_cell_size
        depare_grid_dims
        bank_seg_v
        bank_seg_lsq
        bank_grid
        bank_grid_origin
        bank_grid_cell_size
        bank_grid_dims        
        vessel_beam
        safety_margin_m
        k_bank
        R_min
        corner_min_deg
        max_segment_length_m
    end

     methods
        function obj = planner(pgon_memory, varargin)
            % planner constructor
            p = inputParser;
            addParameter(p, 'VesselBeam', 5.05, @(x) validateattributes(x, {'double'}, {'scalar', '>', 0}));
            addParameter(p, 'SafetyMargin', 5.5, @(x) validateattributes(x, {'double'}, {'scalar', '>=', 0}));
            addParameter(p, 'KBank', 30.0, @(x) validateattributes(x, {'double'}, {'scalar', '>=', 0}));
            addParameter(p, 'RMin', 150.0, @(x) validateattributes(x, {'double'}, {'scalar', '>=', 0}));
            addParameter(p, 'CornerMinDeg', 10.0, @(x) validateattributes(x, {'double'}, {'scalar', '>=', 0}));
            addParameter(p, 'MaxSegmentLength', 50.0, @(x) validateattributes(x, {'double'}, {'scalar', '>', 0}));
            parse(p, varargin{:});
            obj.pgon_memory = pgon_memory;
            obj.vessel_beam = p.Results.VesselBeam;
            obj.safety_margin_m = p.Results.SafetyMargin;
            obj.k_bank = p.Results.KBank;
            obj.R_min = p.Results.RMin;
            obj.corner_min_deg = p.Results.CornerMinDeg;
            obj.max_segment_length_m = p.Results.MaxSegmentLength;

            % --- Graph cache -------------------------------------------------
            [cacheFile, cacheStamp] = local_graph_cache_file(pgon_memory, [obj.vessel_beam, ...
                obj.safety_margin_m, obj.k_bank, obj.R_min, obj.corner_min_deg, obj.max_segment_length_m]);
            if ~isempty(cacheFile) && isfile(cacheFile)
                try
                    S = load(cacheFile, 'planner_obj');
                    obj = S.planner_obj;
                    fprintf('Planner graph cache: hit (%s)%s', cacheFile, newline);
                    return;
                catch
                    % Unreadable or stale-format cache: fall through and rebuild.
                end
            end

            obj = obj.extractData();
            obj = obj.prepareBankGeometry();
            obj = obj.buildGraph();
            obj = obj.checkAndConnectComponents();

            if ~isempty(cacheFile)
                try
                    planner_obj = obj;
                    save(cacheFile, 'planner_obj', 'cacheStamp', '-v7.3');
                    local_prune_stale_graphs(fileparts(cacheFile), cacheFile, cacheStamp);
                catch ME
                    warning('maps:planner:cacheWriteFailed', ...
                        'Planner graph cache not written (%s): %s', cacheFile, ME.message);
                end
            end
        end

        function obj = plan_path(obj, given_point1, given_point2)
            % This function plans the path from given_point1 to given_point2.
            % It checks if the points are inside the polygon, 
            % finds the nearest segments, and plans the path accordingly.
            % It also attaches literal endpoints if necessary and audits the path clearance.
            
            obj.given_point1 = given_point1;
            obj.given_point2 = given_point2;
            
            % Check if the given points are inside the polygon
            in_polygon1=obj.is_point_inside_polygon(given_point1);
            in_polygon2=obj.is_point_inside_polygon(given_point2);

                % Check if the points are inside the polygon_land
            in_polygon_land1 = obj.is_point_inside_polygon_land(given_point1);
            in_polygon_land2 = obj.is_point_inside_polygon_land(given_point2);

            if in_polygon1 && in_polygon2
                    disp('Starting point and ending point set successfully');
                    disp(['Starting point: ', num2str(given_point1)]);
                    disp(['Ending point: ', num2str(given_point2)]);
                elseif (in_polygon_land1 || in_polygon_land2)
                    % Points are outside polygon but inside polygon_land
                    if ~in_polygon1
                        disp(['Starting point is outside the boundary: ', num2str(given_point1)]);
                    end
                    if ~in_polygon2
                        disp(['Ending point is outside the boundary: ', num2str(given_point2)]);
                    end
                    fprintf('The selected points are outside the boundary.\nThe simulation will proceed with valid points.');
                else
                    % Points are outside both polygon and polygon_land
                    error('The selected points are outside the map. Please choose points within the map or default points');
             end


            [obj, start_segment, end_segment, start_point, end_point] = obj.findNearestPoints(given_point1, given_point2);
            
            if start_segment == end_segment
            % Determine whether the start and end point are on the same segment
                obj = obj.planDirectPath(start_segment, start_point, end_point);
            else
                obj = obj.planShortestPath(start_segment, end_segment, start_point, end_point);
            end

            obj = obj.attachLiteralEndpoints(in_polygon1, in_polygon2);

            obj = obj.pruneShortLegs();

            obj = obj.smoothArcsAtCorners();

            obj = obj.densifyPath();
            obj = obj.pullToCenter();

            obj = obj.pruneShortLegs();

            obj = obj.auditPathClearance();
      end
        

        function [given_point1, given_point2] = generate_random_points(obj)
           % Generate random points method
           rng('shuffle'); % Make sure the random number generator is different each time it is run

            % Pick two points at random
            num_points = size(obj.all_points, 1);
            selected_indices = randperm(num_points, 2);
            selected_points1 = obj.all_points(selected_indices(1), :);
            selected_points2 = obj.all_points(selected_indices(2), :);

            % Add random noise in the range +- 0.004 to X and +- 0.002 to Y
            noise_x = 0.004 * (2 * rand(1, 1) - 1);
            noise_y = 0.002 * (2 * rand(1, 1) - 1);

            given_point1 = selected_points1 + [noise_x, noise_y];
            given_point2 = selected_points2 + [noise_x, noise_y];
        end

        function plot_path(obj,num)
            % plot_path method
            % Draws the graph and path with varying levels of detail based on the input number.
            %   num - Controls the content to be plotted
            %         1: All information
            %         2: Only waypoints, start point, end point, without node and best path
                hold on;

            switch num
    
            case 1
                % Plot the full graph with all information
                h = plot(obj.G, 'XData', obj.unique_coords(:, 1), 'YData', obj.unique_coords(:, 2));
                highlight(h, obj.best_path, 'EdgeColor', 'r', 'LineWidth', 2);
                plot(obj.given_point1(1), obj.given_point1(2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
                plot(obj.given_point2(1), obj.given_point2(2), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');

            scatter_handle = scatter(obj.path_points(:, 1), obj.path_points(:, 2), 10, 'k', 'filled');
            % Store the depth data in the 'UserData' property
            set(scatter_handle, 'UserData', obj.path_depths);
        
            datacursormode off;
            
            dcm_obj = datacursormode(gcf);
            set(dcm_obj, 'UpdateFcn', @obj.myupdatefcn);

                title('Map Area with Navigation Data');
                xlabel('X Coordinate');
                ylabel('Y Coordinate');
    
           case 2
                % Plot only waypoints, start point, end point, and the best path
                plot(obj.given_point1(1), obj.given_point1(2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
                plot(obj.given_point2(1,1), obj.given_point2(2), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
                plot(obj.path_points(:, 1), obj.path_points(:, 2), 'k.', 'MarkerSize', 10);
                title('Waypoints and Best Path');
                xlabel('X Coordinate');
                ylabel('Y Coordinate');
    
            otherwise
                error('Invalid input number. Please choose 1 or 2.');
            end
%              Scale to the area between the red and green dots
%             x_min = min(obj.given_point1(1), obj.given_point2(1)) - 0.01;
%             x_max = max(obj.given_point1(1), obj.given_point2(1)) + 0.01;
%             y_min = min(obj.given_point1(2), obj.given_point2(2)) - 0.01;
%             y_max = max(obj.given_point1(2), obj.given_point2(2)) + 0.01;
%             xlim([x_min x_max]);
%             ylim([y_min y_max]);
%             Scale from the starting point
            
            x_center = obj.path_points(1,1);
            y_center = obj.path_points(1,2);
            x_min = x_center - 0.015;
            x_max = x_center + 0.015;
            y_min = y_center - 0.015;
            y_max = y_center + 0.015;
            xlim([x_min x_max]);
            ylim([y_min y_max]);


            hold off;
        end

function txt = myupdatefcn(obj, ~, event_obj)
    % Customize the text of the data

    pos = get(event_obj, 'Position');
    % Gets depth data from the drawing object's 'UserData'
    target = get(event_obj, 'Target');
    depth_data = get(target, 'UserData');

    x = obj.path_points(:, 1);
    y = obj.path_points(:, 2);
    idx = find(abs(x - pos(1)) < 1e-6 & abs(y - pos(2)) < 1e-6, 1);
    if isempty(idx)
        depth = NaN;
    else
        depth = depth_data(idx);
    end

    txt = {['X: ', num2str(pos(1))], ...
           ['Y: ', num2str(pos(2))], ...
           ['Depth: ', num2str(depth)]};
end

        function plot_path_points_with_numbers(obj)
                %only for test

                % pl.plot_path_points_with_numbers(); %testing
                
                % Plot path points with numbers
                figure;
                hold on;
                
                % Plot each point and its index
                for i = 1:size(obj.path_points, 1)
                    plot(obj.path_points(i, 1), obj.path_points(i, 2), 'bo', 'MarkerSize', 8);
                    text(obj.path_points(i, 1), obj.path_points(i, 2), num2str(i), 'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'right');
                end
                
                title('Path Points with Numbers');
                xlabel('X Coordinate');
                ylabel('Y Coordinate');
                hold off;
        end
end


       methods (Access = private)
        function obj = extractData(obj)
            % Extract data method
            % Extracts segment data and polygon data from pgon_memory
            index1 = find(strcmp({obj.pgon_memory.name}, 'wtwaxs'));
            lines_data = obj.pgon_memory(index1).lines;
            info_data = obj.pgon_memory(index1).info;

            index2 = find(strcmp({obj.pgon_memory.name}, 'depare'));
            polygon_data = obj.pgon_memory(index2).polygons;
            obj.polygon = polygon_data.Vertices; 
            % Cache the depare polyshape here, reusing the object the processor
            % already built. 
            obj.depare_polyshape = polygon_data;
            obj.nav_polygon = decimate_rings(obj.polygon, 5);

            depare_info = obj.pgon_memory(index2).info;
            n_depare = numel(depare_info);
            bbox = zeros(n_depare, 4);
            for di = 1:n_depare
                bb = depare_info(di).boundingbox;
                bbox(di, :) = [bb(1,1), bb(2,1), bb(1,2), bb(2,2)];
                px = depare_info(di).X;
                py = depare_info(di).Y;
                while ~isempty(px) && isnan(px(end))
                    px(end) = []; py(end) = [];
                end
                if ~isempty(px) && (px(1) ~= px(end) || py(1) ~= py(end))
                    px(end+1) = px(1); py(end+1) = py(1); 
                end
                depare_info(di).X = px;
                depare_info(di).Y = py;
            end
            obj.depare_info_polys = depare_info;
            obj.depare_bbox_mat = bbox;

            d_cs = 0.005;
            obj.depare_grid_cell_size = d_cs;
            d_origin = [min(bbox(:,1)), min(bbox(:,3))] - d_cs;
            obj.depare_grid_origin = d_origin;
            d_nx = ceil((max(bbox(:,2)) - d_origin(1)) / d_cs) + 1;
            d_ny = ceil((max(bbox(:,4)) - d_origin(2)) / d_cs) + 1;
            obj.depare_grid_dims = [d_nx, d_ny];
            d_grid = cell(d_nx, d_ny);
            for di = 1:n_depare
                gx_lo = max(1, floor((bbox(di,1) - d_origin(1)) / d_cs) + 1);
                gx_hi = min(d_nx, floor((bbox(di,2) - d_origin(1)) / d_cs) + 1);
                gy_lo = max(1, floor((bbox(di,3) - d_origin(2)) / d_cs) + 1);
                gy_hi = min(d_ny, floor((bbox(di,4) - d_origin(2)) / d_cs) + 1);
                for gx = gx_lo:gx_hi
                    for gy = gy_lo:gy_hi
                        d_grid{gx, gy} = [d_grid{gx, gy}, di];
                    end
                end
            end
            obj.depare_grid = d_grid;

            index3 = find(strcmp({obj.pgon_memory.name}, 'lndare'));
            polygon_data_land = obj.pgon_memory(index3).polygons;
            obj.polygon_land = polygon_data_land.Vertices; 

            x = lines_data(1, :);
            y = lines_data(2, :);

            start_idx = 1;
            for i = 1:length(x)
                if isnan(x(i))
                    if start_idx < i-1
                        segment.x = x(start_idx:i-1);
                        segment.y = y(start_idx:i-1);
                        % Remove overlapped points
                        [unique_points, unique_indices] = unique([segment.x', segment.y'], 'rows', 'stable');
                        segment.x = unique_points(:, 1)';
                        segment.y = unique_points(:, 2)';
                        % Assign segment to the corresponding region
                        for j = 1:length(info_data)
                            if ismember(segment.x(1), info_data(j).X) && ismember(segment.y(1), info_data(j).Y)
                                segment.region = info_data(j).sourceFile; % Assign the region/label from info_data
                                break;
                            end
                        end
                        obj.segments{end+1} = segment;
                    end
                    start_idx = i + 1;
                elseif i == length(x)
                    if start_idx <= i
                        segment.x = x(start_idx:i);
                        segment.y = y(start_idx:i);
                        % Remove overlapped points
                        [unique_points, unique_indices] = unique([segment.x', segment.y'], 'rows', 'stable');
                        segment.x = unique_points(:, 1)';
                        segment.y = unique_points(:, 2)';
                        % Assign segment to the corresponding region
                        for j = 1:length(info_data)
                            if ismember(segment.x(1), info_data(j).X) && ismember(segment.y(1), info_data(j).Y)
                                segment.region = info_data(j).sourceFile; % Assign the region/label from info_data
                                break;
                            end
                        end
                        obj.segments{end+1} = segment;
                    end
                end
            end

            endpoints = [];
            all_points = [];
            for i = 1:length(obj.segments)
                segment = obj.segments{i};
                endpoints = [endpoints; segment.x(1), segment.y(1); segment.x(end), segment.y(end)];
                all_points = [all_points; [segment.x(:), segment.y(:)]];
            end
            obj.unique_coords = unique(endpoints, 'rows', 'stable');
            obj.all_points=all_points;
        end

        function obj = buildGraph(obj)
            % Build graph with edge weights
            % w = length_m + k_bank * length_m / max(eps, min_clearance_m)
            % so the Dijkstra optimiser prefers wide-channel routes.
            n_seg = length(obj.segments);
            edges = zeros(n_seg, 2);
            weights = zeros(n_seg, 1);
            for i = 1:n_seg
                segment = obj.segments{i};
                start_node = [segment.x(1), segment.y(1)];
                end_node = [segment.x(end), segment.y(end)];
                edges(i, 1) = find(ismember(obj.unique_coords, start_node, 'rows'));
                edges(i, 2) = find(ismember(obj.unique_coords, end_node, 'rows'));
                weights(i) = obj.computeSegmentWeight(segment);
            end
            obj.edges = edges;
            obj.edge_weights = weights;
            obj.G = graph(edges(:, 1), edges(:, 2), weights);
        end

        function w = computeSegmentWeight(obj, segment)
            pts = [segment.x(:), segment.y(:)];
            pts_m = (pts - obj.bank_anchor_lonlat) .* obj.bank_m_per_deg;
            length_m = sum(vecnorm(diff(pts_m, 1, 1), 2, 2));
            % Sample 3 representative points (start, middle, end) instead
            % of every segment vertex; the per-waypoint audit at the end
            % of plan_path still uses every path point at full precision.
            n_pts = size(pts, 1);
            if n_pts <= 3
                sample_idx = 1:n_pts;
            else
                sample_idx = [1, ceil(n_pts / 2), n_pts];
            end
            min_clearance = inf;
            for k = sample_idx
                c = obj.bank_clearance(pts(k, :));
                if c < min_clearance
                    min_clearance = c;
                end
            end
            threshold = obj.vessel_beam / 2 + obj.safety_margin_m;
            shortfall = max(0, threshold - min_clearance);
            w = length_m + obj.k_bank * length_m / max(eps, min_clearance) + obj.k_bank * length_m * shortfall;
        end

        function obj = checkAndConnectComponents(obj)
            % This function checks if the graph has multiple connected
            % components and connects them with synthetic edges so the
            % planner can route across chart-tile edges and similar gaps.
            local_bridge_threshold_m = 100;

            n_nodes = size(obj.unique_coords, 1);
            coords_m = (obj.unique_coords - obj.bank_anchor_lonlat) .* obj.bank_m_per_deg;
            bins = conncomp(obj.G);

            if n_nodes >= 2
                K = min(n_nodes, 6);
                [idx_knn, dist_knn] = knnsearch(coords_m, coords_m, 'K', K);
                new_pairs = zeros(0, 2);
                new_dists = zeros(0, 1);
                for i = 1:n_nodes
                    for k = 2:K
                        j = idx_knn(i, k);
                        d_m = dist_knn(i, k);
                        if i < j && bins(i) ~= bins(j) && d_m < local_bridge_threshold_m ...
                                && obj.leg_is_navigable(obj.unique_coords(i, :), obj.unique_coords(j, :))
                            new_pairs(end+1, :) = [i, j];
                            new_dists(end+1, 1) = d_m;
                        end
                    end
                end
                if ~isempty(new_pairs)
                    obj.edges = [obj.edges; new_pairs];
                    obj.edge_weights = [obj.edge_weights; new_dists];
                    obj.G = graph(obj.edges(:, 1), obj.edges(:, 2), obj.edge_weights);
                    bins = conncomp(obj.G);
                end
            end

            num_components = max(bins);
            if num_components > 1
                % Connect the remaining components with one Kruskal pass.
                nTryPerPair = 25;

                comp_nodes = cell(1, num_components);
                for i = 1:num_components
                    comp_nodes{i} = find(bins == i);
                end

                cI = {}; cJ = {}; cD = {};
                for i = 1:num_components
                    for j = i+1:num_components
                        ni = comp_nodes{i};
                        nj = comp_nodes{j};
                        D = pdist2(coords_m(ni, :), coords_m(nj, :));
                        [dsort, ord] = sort(D(:), 'ascend');
                        nTry = min(numel(ord), nTryPerPair);
                        [r, c] = ind2sub(size(D), ord(1:nTry));
                        cI{end+1} = reshape(ni(r(:)), [], 1); 
                        cJ{end+1} = reshape(nj(c(:)), [], 1); 
                        cD{end+1} = reshape(dsort(1:nTry), [], 1); 
                    end
                end
                CI = vertcat(cI{:}); CJ = vertcat(cJ{:}); CD = vertcat(cD{:});
                [CD, ord] = sort(CD, 'ascend');
                CI = CI(ord); CJ = CJ(ord);

                root = 1:num_components;
                nJoin = 0;
                addP = zeros(0, 2); addW = zeros(0, 1);

                % Pass 1: navigable legs only.
                for q = 1:numel(CD)
                    if nJoin >= num_components - 1; break; end
                    [a, root] = local_uf_find(root, bins(CI(q)));
                    [b, root] = local_uf_find(root, bins(CJ(q)));
                    if a == b; continue; end
                    if obj.leg_is_navigable(obj.unique_coords(CI(q), :), ...
                                            obj.unique_coords(CJ(q), :))
                        root(a) = b;
                        nJoin = nJoin + 1;
                        addP(end+1, :) = [CI(q), CJ(q)]; 
                        addW(end+1, 1) = CD(q); 
                    end
                end

                % Pass 2: where no navigable leg spans a gap, fall back to the closest
                % leg so the graph still connects.
                if nJoin < num_components - 1
                    for q = 1:numel(CD)
                        if nJoin >= num_components - 1; break; end
                        [a, root] = local_uf_find(root, bins(CI(q)));
                        [b, root] = local_uf_find(root, bins(CJ(q)));
                        if a == b; continue; end
                        root(a) = b;
                        nJoin = nJoin + 1;
                        addP(end+1, :) = [CI(q), CJ(q)]; 
                        addW(end+1, 1) = CD(q); 
                    end
                end

                if ~isempty(addP)
                    obj.edges = [obj.edges; addP];
                    obj.edge_weights = [obj.edge_weights; addW];
                    obj.G = graph(obj.edges(:, 1), obj.edges(:, 2), obj.edge_weights);
                end
            end
        end

        function [obj, start_segment, end_segment,start_point,end_point] = findNearestPoints(obj, given_point1, given_point2)
            % Find nearest points method
            segment_indices = [];
            for i = 1:length(obj.segments)
                segment = obj.segments{i};
                num_points = length(segment.x);
                segment_indices = [segment_indices; repmat(i, num_points, 1)];
            end
            % Consider the nearest few nodes and take the first whose
            % connecting leg stays inside the water polygon.
            nCand = min(10, size(obj.all_points, 1));
            cand1 = knnsearch(obj.all_points, given_point1, 'K', nCand);
            cand2 = knnsearch(obj.all_points, given_point2, 'K', nCand);
            start_point = obj.pick_navigable_node(given_point1, cand1);
            end_point   = obj.pick_navigable_node(given_point2, cand2);
            start_segment = segment_indices(start_point);
            end_segment = segment_indices(end_point);
            
        end

        function obj = planDirectPath(obj, segment, start_point, end_point)
            % Plan direct path method
            start_point_coords = obj.all_points(start_point, :);
            end_point_coords = obj.all_points(end_point, :); 
            
            all_segment_points = [obj.segments{segment}.x', obj.segments{segment}.y'];
            start_point_idx = find(ismember(all_segment_points, start_point_coords, 'rows'));
            end_point_idx = find(ismember(all_segment_points, end_point_coords, 'rows'));
 
            if start_point_idx < end_point_idx
                obj.path_points = all_segment_points(start_point_idx:end_point_idx, :);
            else
                obj.path_points = all_segment_points(start_point_idx:-1:end_point_idx, :);
            end
            [direct_path_depths, direct_path_points]=obj.segmentDepthRecognition_ForStartAndEnd(segment, obj.path_points);
            obj.path_points = direct_path_points;
            obj.path_depths = direct_path_depths;
        end

        function obj = planShortestPath(obj, start_segment, end_segment, start_point, end_point)
            % This function plans the shortest path between two points that are on different segments.
            % It computes the shortest path using Dijkstra's algorithm. 
            % It also performs depth recognition for each segment of the path.
            
            % Find the actual starting point in the starting point section
            start_point_coords = obj.all_points(start_point, :);
            end_point_coords = obj.all_points(end_point, :); 
            % Extracts the data from the structure array and converts it to an Nx2 matrix
            start_all_segment_points = [obj.segments{start_segment}.x', obj.segments{start_segment}.y'];
            end_all_segment_points = [obj.segments{end_segment}.x', obj.segments{end_segment}.y'];
            start_point_idx = find(ismember(start_all_segment_points, start_point_coords, 'rows'));
            end_point_idx = find(ismember(end_all_segment_points, end_point_coords, 'rows'));
            
            start_segment_points = obj.segments{start_segment};
            end_segment_points = obj.segments{end_segment};

            start_node1 = [start_segment_points.x(1), start_segment_points.y(1)];
            start_node2 = [start_segment_points.x(end), start_segment_points.y(end)];
            end_node1 = [end_segment_points.x(1), end_segment_points.y(1)];
            end_node2 = [end_segment_points.x(end), end_segment_points.y(end)];

            start_index1 = find(ismember(obj.unique_coords, start_node1, 'rows'));
            start_index2 = find(ismember(obj.unique_coords, start_node2, 'rows'));
            end_index1 = find(ismember(obj.unique_coords, end_node1, 'rows'));
            end_index2 = find(ismember(obj.unique_coords, end_node2, 'rows'));

            % Pick the start/end-segment endpoint pair whose Dijkstra
            % cost (length + bank-clearance penalty, computed in buildGraph) is smallest.
            path_indices = [
                start_index1, end_index1;
                start_index1, end_index2;
                start_index2, end_index1;
                start_index2, end_index2
            ];

            min_cost = inf;
            best_path = [];
            best_path_indices = [];
            for i = 1:size(path_indices, 1)
                [path, cost] = shortestpath(obj.G, path_indices(i, 1), path_indices(i, 2));
                if cost < min_cost
                    min_cost = cost;
                    best_path = path;
                    best_path_indices = path_indices(i, :);
                end
            end
            obj.best_path = best_path;

            start_all_segment_points = [obj.segments{start_segment}.x', obj.segments{start_segment}.y'];
            end_all_segment_points = [obj.segments{end_segment}.x', obj.segments{end_segment}.y'];

            start_path_index = find(ismember(start_all_segment_points, obj.unique_coords(best_path_indices(1), :), 'rows'));
            end_path_index = find(ismember(end_all_segment_points, obj.unique_coords(best_path_indices(2), :), 'rows'));

            if start_point_idx < start_path_index
                start_path = start_all_segment_points(start_point_idx:start_path_index, :);
            else
                start_path = start_all_segment_points(start_point_idx:-1:start_path_index, :);
            end

            if end_path_index < end_point_idx
                end_path = end_all_segment_points(end_path_index:end_point_idx, :);
            else
                end_path = end_all_segment_points(end_path_index:-1:end_point_idx, :);
            end

            [start_path_depths, start_path_points] = obj.segmentDepthRecognition_ForStartAndEnd(start_segment,start_path);
            [end_path_depths, end_path_points] = obj.segmentDepthRecognition_ForStartAndEnd(end_segment,end_path);
            obj.path_points = [start_path_points]; % Reset path_points to build it correctly
            obj.path_depths = [start_path_depths];

            for i = 1:length(obj.best_path)-1
                current_node = obj.best_path(i);
                next_node = obj.best_path(i+1);

                % Find the segment that connects these nodes
                found_segment = false;
                for j = 1:length(obj.segments)
                    segment = obj.segments{j};
                    start_node = find(ismember(obj.unique_coords, [segment.x(1), segment.y(1)], 'rows'));
                    end_node = find(ismember(obj.unique_coords, [segment.x(end), segment.y(end)], 'rows'));
                    if (start_node == current_node && end_node == next_node)
                        segment_points = [segment.x(:), segment.y(:)];
                    elseif (start_node == next_node && end_node == current_node)
                        segment_points = flipud([segment.x(:), segment.y(:)]);
                    else
                        continue;
                    end
                    segment_name = segment.region;
                    [segment_polygon_depths, segment_points_path] = obj.segmentDepthRecognition_ForLoop(segment_name, segment_points);
                    obj.path_points = [obj.path_points; segment_points_path];
                    obj.path_depths = [obj.path_depths; segment_polygon_depths];
                    found_segment = true;
                    break;
                end
                if ~found_segment
                    % As a fallback, if no segment is found, just connect the nodes directly
                    next_coord = obj.unique_coords(next_node, :);
                    obj.path_points = [obj.path_points; next_coord];
                    obj.path_depths = [obj.path_depths; NaN];
                end
            end
            obj.path_points = [obj.path_points; end_path_points];
            obj.path_depths = [obj.path_depths; end_path_depths];
            obj = obj.removeDuplicatePoints();
        end

        function obj = pullToCenter(obj)
            if isempty(obj.bank_seg_starts_m) || size(obj.path_points, 1) < 3
                return;
            end
            n = size(obj.path_points, 1);
            edge_skip = 3;
            k_lo = max(2, edge_skip + 1);
            k_hi = min(n - 1, n - edge_skip);
            if k_lo > k_hi
                return;
            end

            starts_m = obj.bank_seg_starts_m;
            ends_m = obj.bank_seg_ends_m;
            sv = obj.bank_seg_v;
            sl = obj.bank_seg_lsq;
            anchor = obj.bank_anchor_lonlat;
            m_per_deg = obj.bank_m_per_deg;
            polys = obj.depare_info_polys;
            d_grid = obj.depare_grid;
            d_origin = obj.depare_grid_origin;
            d_cs = obj.depare_grid_cell_size;
            d_dims = obj.depare_grid_dims;
            has_depare = ~isempty(d_grid);
            path_pts = obj.path_points;

            seg_min_x = min(starts_m(:,1), ends_m(:,1));
            seg_max_x = max(starts_m(:,1), ends_m(:,1));
            seg_min_y = min(starts_m(:,2), ends_m(:,2));
            seg_max_y = max(starts_m(:,2), ends_m(:,2));
            radius = 300;

            nb_starts = cell(n, 1);
            nb_sv = cell(n, 1);
            nb_sl = cell(n, 1);
            for k = k_lo:k_hi
                p_m = (path_pts(k, :) - anchor) .* m_per_deg;
                mask = seg_max_x >= p_m(1) - radius & seg_min_x <= p_m(1) + radius & ...
                       seg_max_y >= p_m(2) - radius & seg_min_y <= p_m(2) + radius;
                idx = find(mask);
                nb_starts{k} = starts_m(idx, :);
                nb_sv{k} = sv(idx, :);
                nb_sl{k} = sl(idx);
            end

            % Cap how far any point may travel from where the router put it.
            orig_m = (obj.path_points - anchor) .* m_per_deg;
            seg_len = vecnorm(diff(orig_m, 1, 1), 2, 2);
            cap_m = inf(n, 1);
            if numel(seg_len) >= 2
                cap_m(2:end-1) = 0.5 * min(seg_len(1:end-1), seg_len(2:end));
            end

            for iter = 1:10
                max_shift_m = 0;
                for k = k_lo:k_hi
                    ks = nb_starts{k};
                    if isempty(ks)
                        continue;
                    end
                    ksv = nb_sv{k};
                    ksl = nb_sl{k};
                    p_m = (path_pts(k, :) - anchor) .* m_per_deg;

                    w = p_m - ks;
                    t = sum(w .* ksv, 2) ./ ksl;
                    t = max(0, min(1, t));
                    proj = ks + t .* ksv;
                    diffs = p_m - proj;
                    dists = vecnorm(diffs, 2, 2);

                    [d1, idx1] = min(dists);
                    if d1 < eps
                        continue;
                    end
                    dir1 = diffs(idx1, :) / d1;

                    cos_opp = (diffs ./ max(dists, eps)) * dir1.';
                    opposite_mask = cos_opp < -0.3;
                    opposite_mask(idx1) = false;
                    if ~any(opposite_mask)
                        continue;
                    end
                    opposite_dists = dists;
                    opposite_dists(~opposite_mask) = inf;
                    [~, idx2] = min(opposite_dists);

                    shift_m = ((proj(idx1, :) + proj(idx2, :)) / 2 - p_m) * 0.5;
                    s = norm(shift_m);
                    if s < 0.1
                        continue;
                    end
                    new_lonlat = path_pts(k, :) + shift_m ./ m_per_deg;

                    % Clamp cumulative travel before the water test, so the
                    % point that gets validated is the one actually committed.
                    new_m = (new_lonlat - anchor) .* m_per_deg;
                    off = new_m - orig_m(k, :);
                    off_n = norm(off);
                    if off_n > cap_m(k)
                        new_m = orig_m(k, :) + off * (cap_m(k) / off_n);
                        new_lonlat = new_m ./ m_per_deg + anchor;
                        s = norm(new_m - (path_pts(k, :) - anchor) .* m_per_deg);
                        if s < 0.1
                            continue;
                        end
                    end

                    if has_depare && s > 3
                        x = new_lonlat(1); y = new_lonlat(2);
                        gx = floor((x - d_origin(1)) / d_cs) + 1;
                        gy = floor((y - d_origin(2)) / d_cs) + 1;
                        inside = false;
                        if gx >= 1 && gx <= d_dims(1) && gy >= 1 && gy <= d_dims(2)
                            cand = d_grid{gx, gy};
                            for ci = 1:numel(cand)
                                if inpolygon(x, y, polys(cand(ci)).X, polys(cand(ci)).Y)
                                    inside = true;
                                    break;
                                end
                            end
                        end
                        if ~inside
                            continue;
                        end
                    end

                    if s > max_shift_m
                        max_shift_m = s;
                    end
                    path_pts(k, :) = new_lonlat;
                end
                if max_shift_m < 0.5
                    break;
                end
            end
            obj.path_points = path_pts;
        end

        function obj = densifyPath(obj)
            % This function densifies the path by adding intermediate points between
            % existing path points if the distance between them exceeds max_segment_length_m.
            if size(obj.path_points, 1) < 2 || obj.max_segment_length_m <= 0
                return;
            end
            max_len = obj.max_segment_length_m;
            seg_m = vecnorm(diff(obj.path_points) .* obj.bank_m_per_deg, 2, 2);
            n_segs = numel(seg_m);
            n_extra = max(0, ceil(seg_m / max_len) - 1);
            if all(n_extra == 0)
                return;
            end
            sync_depths = numel(obj.path_depths) == size(obj.path_points, 1);
            new_pts = cell(n_segs + 1, 1);
            new_dep = cell(n_segs + 1, 1);
            for k = 1:n_segs
                if n_extra(k) > 0
                    t = (1:n_extra(k)).' / (n_extra(k) + 1);
                    p0 = obj.path_points(k, :);
                    p1 = obj.path_points(k+1, :);
                    new_pts{k} = [p0; p0 + t .* (p1 - p0)];
                    if sync_depths
                        d0 = obj.path_depths(k);
                        d1 = obj.path_depths(k+1);
                        new_dep{k} = [d0; d0 + t * (d1 - d0)];
                    end
                else
                    new_pts{k} = obj.path_points(k, :);
                    if sync_depths
                        new_dep{k} = obj.path_depths(k);
                    end
                end
            end
            new_pts{end} = obj.path_points(end, :);
            obj.path_points = vertcat(new_pts{:});
            if sync_depths
                new_dep{end} = obj.path_depths(end);
                obj.path_depths = vertcat(new_dep{:});
            end
        end

        function idx = furthestClearReach(obj, pt, fromStart)
            % Index of the path point furthest along the route that pt can join
            % by a straight line staying in the water and clear of the banks.
            n = size(obj.path_points, 1);
            if fromStart
                order = n:-1:1;
                idx = 1;
            else
                order = 1:n;
                idx = n;
            end
            c0 = inf;
            if ~isempty(obj.bank_seg_starts_m)
                c0 = obj.clearanceAtPoints(pt);
            end
            for i = order
                q = obj.path_points(i, :);
                if fromStart
                    a = pt; b = q;
                else
                    a = q; b = pt;
                end
                if obj.isLineInDepare(a, b) && obj.isLineClear(a, b, c0, fromStart)
                    idx = i;
                    return;
                end
            end
        end

        function tf = isLineClear(obj, p, q, c0, clicked_at_p)
            % True when the straight shortcut from p to q holds the same bank
            % clearance the final audit demands.
            tf = true;
            if isempty(obj.bank_seg_starts_m)
                return;
            end
            step_m = 5;
            d_m = norm((q - p) .* obj.bank_m_per_deg);
            ns = max(2, min(400, ceil(d_m / step_m) + 1));
            s = linspace(0, 1, ns).';
            line_pts = p + s .* (q - p);
            thr = obj.vessel_beam / 2 + obj.safety_margin_m;
            if nargin >= 4 && c0 < thr
                % A clicked point already inside the margin: ramp the requirement up from its own clearance over 60 m.
                if clicked_at_p, from_click = s * d_m; else, from_click = (1 - s) * d_m; end
                thr = min(thr, c0 + (thr - c0) * from_click / 60) - 1e-6;
            end
            tf = all(obj.clearanceAtPoints(line_pts) >= thr);
        end

        function obj = pruneShortLegs(obj)
            % Drop waypoints sitting within min_leg_m of the last kept one.
            n = size(obj.path_points, 1);
            if n < 3
                return;
            end
            min_leg_m = 1.0;
            keep = true(n, 1);
            last = 1;
            for i = 2:n-1
                d = norm((obj.path_points(i, :) - obj.path_points(last, :)) .* obj.bank_m_per_deg);
                if d < min_leg_m
                    keep(i) = false;
                else
                    last = i;
                end
            end
            sync_depths = numel(obj.path_depths) == n;
            obj.path_points = obj.path_points(keep, :);
            if sync_depths
                obj.path_depths = obj.path_depths(keep);
            end
        end

        function obj = removeDuplicatePoints(obj)
            % Remove duplicate points from path_points, allowing each point to appear only once
            % and maintaining the original order of appearance
        
            [~, unique_indices] = unique(obj.path_points, 'rows', 'stable');
            
            obj.path_points = obj.path_points(unique_indices, :);
            obj.path_depths = obj.path_depths(unique_indices, :);
        end
        
            function path_points = removeDuplicatePoints_path(obj, path_points)
            % Remove duplicate points from path_points, allowing each point to appear only once
            % and maintaining the original order of appearance
        
            [~, unique_indices] = unique(path_points, 'rows', 'stable');
            
            path_points = path_points(unique_indices, :);
        end
        
            function path_points = smoothPoints_path(obj, path_points)
            % This function smooths the path points by performing linear interpolation.
            % It calculates the distances between consecutive points, computes the 
            % cumulative distance along the path, and then generates new, evenly spaced 
            % points based on a specified lookahead distance. The original path points 
            % are replaced with these new interpolated points.
            if size(path_points, 1) == 1
                return;
            end

            x = path_points(:,1); 
            y = path_points(:,2); 
            distances = sqrt(diff(x).^2 + diff(y).^2);
            % Drop zero-length legs first: duplicate sample points make interp1
            % throw, and they carry no geometry.
            keep = [true; distances > 0];
            x = x(keep); y = y(keep); distances = distances(distances > 0);
            if numel(x) == 1
                path_points = [x, y];
                return;
            end
            cumulative_distances = [0; cumsum(distances)];
            % Take the length from the cumulative vector
            total_distance = cumulative_distances(end);

            % Set the lookahead distance, which determines the spacing between new path points
            lookahead_distance = 0.001; 

            % if all_distance < 0.001
            if total_distance < lookahead_distance
                num_samples = 1;  % at least 1 point (start_point)
            else
                num_samples = floor(total_distance / lookahead_distance);
            end

            uniform_distances = linspace(0, total_distance, num_samples);
%             xx = spline(cumulative_distances, x, uniform_distances);
%             yy = spline(cumulative_distances, y, uniform_distances);
            xx = interp1(cumulative_distances, x, uniform_distances);
            yy = interp1(cumulative_distances, y, uniform_distances);
            path_points = zeros(length(xx), 2);
            path_points(:,1) = xx;
            path_points(:,2) = yy;
        end
        

            function [nan_path_depths, nan_path_points] = segmentDepthRecognition_ForStartAndEnd(obj, nan_segment, nan_path)
            % Perform smoothing and depth discrimination on the start points and end points. Output the smoothed points and depth.
            segment_name = obj.segments{nan_segment}.region;
%             disp(['Start segment belongs to: ', segment_name]);

            nan_path_points=obj.removeDuplicatePoints_path(nan_path);
            nan_path_points=obj.smoothPoints_path(nan_path_points);
            nan_path_depths = nan(size(nan_path_points, 1), 1);
            
            depare_index = find(strcmp({obj.pgon_memory.name}, 'depare'));
            
            if ~isempty(depare_index)
                depare_info = obj.pgon_memory(depare_index).info;
        
                matching_indices = find(strcmp({depare_info.sourceFile}, segment_name));
                
                for k = matching_indices
                    polygon_unit_X = depare_info(k).X;
                    polygon_unit_Y = depare_info(k).Y;
                    bbox = depare_info(k).boundingbox;
        
                    in_bbox = all(nan_path_points >= bbox(1,:), 2) & all(nan_path_points <= bbox(2,:), 2);
                    
                   if any(in_bbox)
                        bbox_indices = find(in_bbox);
                        for idx = bbox_indices'
                            if inpolygon(nan_path_points(idx, 1), nan_path_points(idx, 2), polygon_unit_X, polygon_unit_Y)
                                nan_path_depths(idx) = maps.charted_depth(depare_info(k));
                            end
                        end
                   end
                end
            end
            end

            function [nan_path_depths, nan_path_points] = segmentDepthRecognition_ForLoop(obj, nan_segment_name, nan_path)
            % Perform smoothing and depth discrimination on the mid-segment points. Output the smoothed points and depth.

            depare_index = find(strcmp({obj.pgon_memory.name}, 'depare'));
            if ~isempty(depare_index)
                depare_info = obj.pgon_memory(depare_index).info;
                nan_path_points=obj.removeDuplicatePoints_path(nan_path);
                nan_path_points=obj.smoothPoints_path(nan_path_points);
                nan_path_depths = nan(size(nan_path_points, 1), 1);

                matching_indices = find(strcmp({depare_info.sourceFile}, nan_segment_name));
                
                for k = matching_indices
                    polygon_unit_X = depare_info(k).X;
                    polygon_unit_Y = depare_info(k).Y;
                    bbox = depare_info(k).boundingbox;
        
                    in_bbox = all(nan_path_points >= bbox(1,:), 2) & all(nan_path_points <= bbox(2,:), 2);
                    
                   if any(in_bbox)
                        bbox_indices = find(in_bbox);
                        for idx = bbox_indices'
                            if inpolygon(nan_path_points(idx, 1), nan_path_points(idx, 2), polygon_unit_X, polygon_unit_Y)
                                nan_path_depths(idx) = maps.charted_depth(depare_info(k));
                            end
                        end
                   end
                end
            end
            end

        function obj = attachLiteralEndpoints(obj, use_literal_start, use_literal_end)
            % This function stitches the user-clicked coordinates onto the planned path as
            % the literal first/last waypoint. 
            if use_literal_start
                % Take the furthest path point the literal start can reach by a
                % line that is both inside the water and holds bank clearance.
                keep_from = obj.furthestClearReach(obj.given_point1, true);
                start_depth = obj.lookupDepth(obj.given_point1);
                obj.path_points = [obj.given_point1; obj.path_points(keep_from:end, :)];
                obj.path_depths = [start_depth; obj.path_depths(keep_from:end, :)];
            end
            if use_literal_end
                keep_to = obj.furthestClearReach(obj.given_point2, false);
                end_depth = obj.lookupDepth(obj.given_point2);
                obj.path_points = [obj.path_points(1:keep_to, :); obj.given_point2];
                obj.path_depths = [obj.path_depths(1:keep_to, :); end_depth];
            end
        end

        function junction_idx = findJunctionIndices(obj)
            % Find indices in path_points whose coordinates match a junction
            % node in unique_coords
            if isempty(obj.path_points) || isempty(obj.unique_coords)
                junction_idx = [];
                return;
            end
            tol = 1e-9;
            distances = pdist2(obj.path_points, obj.unique_coords);
            junction_idx = find(min(distances, [], 2) < tol);
        end

        function depth = lookupDepth(obj, point)
            depth = NaN;
            if isempty(obj.depare_grid)
                return;
            end
            x = point(1); y = point(2);
            gx = floor((x - obj.depare_grid_origin(1)) / obj.depare_grid_cell_size) + 1;
            gy = floor((y - obj.depare_grid_origin(2)) / obj.depare_grid_cell_size) + 1;
            if gx < 1 || gx > obj.depare_grid_dims(1) || gy < 1 || gy > obj.depare_grid_dims(2)
                return;
            end
            cand = obj.depare_grid{gx, gy};
            polys = obj.depare_info_polys;
            for ci = 1:numel(cand)
                k = cand(ci);
                if inpolygon(x, y, polys(k).X, polys(k).Y)
                    depth = maps.charted_depth(polys(k));
                    return;
                end
            end
        end

        function obj = prepareBankGeometry(obj)
            verts = obj.polygon;
            if isempty(verts)
                obj.bank_anchor_lonlat = [0, 0];
                obj.bank_m_per_deg = [111320, 111320];
                obj.bank_seg_starts_m = zeros(0, 2);
                obj.bank_seg_ends_m = zeros(0, 2);
                obj.depare_polyshape = polyshape();
                obj.depare_X = [];
                obj.depare_Y = [];
                return;
            end

            valid_rows = ~any(isnan(verts), 2);
            anchor = mean(verts(valid_rows, :), 1);
            m_per_deg_lat = 111320;
            m_per_deg_lon = 111320 * cos(deg2rad(anchor(2)));
            obj.bank_anchor_lonlat = anchor;
            obj.bank_m_per_deg = [m_per_deg_lon, m_per_deg_lat];

            obj.depare_X = verts(:, 1);
            obj.depare_Y = verts(:, 2);

            nan_idx = find(any(isnan(verts), 2));
            ring_starts = [1; nan_idx + 1];
            ring_ends   = [nan_idx - 1; size(verts, 1)];

            seg_starts = zeros(0, 2);
            seg_ends   = zeros(0, 2);
            for r = 1:numel(ring_starts)
                rs = ring_starts(r);
                re = ring_ends(r);
                if re - rs + 1 < 3
                    continue;
                end
                ring = verts(rs:re, :);
                if any(isnan(ring(:)))
                    continue;
                end
                next_ring = [ring(2:end, :); ring(1, :)];
                seg_starts = [seg_starts; ring]; 
                seg_ends   = [seg_ends;   next_ring]; 
            end

            seg_starts_m = (seg_starts - anchor) .* obj.bank_m_per_deg;
            seg_ends_m   = (seg_ends   - anchor) .* obj.bank_m_per_deg;
            obj.bank_seg_starts_m = seg_starts_m;
            obj.bank_seg_ends_m   = seg_ends_m;

            sv = seg_ends_m - seg_starts_m;
            sl = sum(sv .* sv, 2);
            sl(sl < eps) = eps;
            obj.bank_seg_v = sv;
            obj.bank_seg_lsq = sl;

            cell_sz = 200;
            obj.bank_grid_cell_size = cell_sz;
            seg_mid = (seg_starts_m + seg_ends_m) / 2;
            origin = [min(seg_mid(:,1)), min(seg_mid(:,2))] - cell_sz;
            obj.bank_grid_origin = origin;
            gx = floor((seg_mid(:,1) - origin(1)) / cell_sz) + 1;
            gy = floor((seg_mid(:,2) - origin(2)) / cell_sz) + 1;
            nx = max(gx); ny = max(gy);
            obj.bank_grid_dims = [nx, ny];
            grid = cell(nx, ny);
            for si = 1:numel(gx)
                grid{gx(si), gy(si)} = [grid{gx(si), gy(si)}, si];
            end
            obj.bank_grid = grid;
        end

        function clearance_m = bank_clearance(obj, point_lonlat)
            if isempty(obj.bank_seg_starts_m)
                clearance_m = inf;
                return;
            end
            p_m = (point_lonlat - obj.bank_anchor_lonlat) .* obj.bank_m_per_deg;
            g_cs = obj.bank_grid_cell_size;
            g_origin = obj.bank_grid_origin;
            g_dims = obj.bank_grid_dims;
            grid = obj.bank_grid;
            cx = floor((p_m(1) - g_origin(1)) / g_cs) + 1;
            cy = floor((p_m(2) - g_origin(2)) / g_cs) + 1;
            sr = 3;
            cx_lo = max(1, cx-sr); cx_hi = min(g_dims(1), cx+sr);
            cy_lo = max(1, cy-sr); cy_hi = min(g_dims(2), cy+sr);
            sub = grid(cx_lo:cx_hi, cy_lo:cy_hi);
            idx = [sub{:}];
            if isempty(idx)
                clearance_m = inf;
                return;
            end
            w = p_m - obj.bank_seg_starts_m(idx, :);
            t = sum(w .* obj.bank_seg_v(idx, :), 2) ./ obj.bank_seg_lsq(idx);
            t = max(0, min(1, t));
            proj = obj.bank_seg_starts_m(idx, :) + t .* obj.bank_seg_v(idx, :);
            clearance_m = min(vecnorm(p_m - proj, 2, 2));
        end

        function ok = isLineInDepare(obj, p1_lonlat, p2_lonlat)
            if isempty(obj.depare_grid)
                ok = true;
                return;
            end
            diff_m = (p2_lonlat - p1_lonlat) .* obj.bank_m_per_deg;
            len_m = norm(diff_m);
            n_samp = max(2, ceil(len_m / 30));
            polys = obj.depare_info_polys;
            d_grid = obj.depare_grid;
            d_origin = obj.depare_grid_origin;
            d_cs = obj.depare_grid_cell_size;
            d_dims = obj.depare_grid_dims;
            n_out = 0;
            delta = (p2_lonlat - p1_lonlat) / (n_samp - 1);
            for si = 0:n_samp-1
                pt = p1_lonlat + si * delta;
                x = pt(1); y = pt(2);
                gx = floor((x - d_origin(1)) / d_cs) + 1;
                gy = floor((y - d_origin(2)) / d_cs) + 1;
                found = false;
                if gx >= 1 && gx <= d_dims(1) && gy >= 1 && gy <= d_dims(2)
                    cand = d_grid{gx, gy};
                    for ci = 1:numel(cand)
                        if inpolygon(x, y, polys(cand(ci)).X, polys(cand(ci)).Y)
                            found = true;
                            break;
                        end
                    end
                end
                if ~found
                    n_out = n_out + 1;
                    if n_out > 2
                        ok = false;
                        return;
                    end
                end
            end
            ok = true;
        end

        function in = isInDepare(obj, qx, qy)
            n_q = numel(qx);
            in = false(n_q, 1);
            polys = obj.depare_info_polys;
            d_grid = obj.depare_grid;
            d_origin = obj.depare_grid_origin;
            d_cs = obj.depare_grid_cell_size;
            d_dims = obj.depare_grid_dims;
            for qi = 1:n_q
                x = qx(qi);
                y = qy(qi);
                gx = floor((x - d_origin(1)) / d_cs) + 1;
                gy = floor((y - d_origin(2)) / d_cs) + 1;
                if gx < 1 || gx > d_dims(1) || gy < 1 || gy > d_dims(2)
                    continue;
                end
                cand = d_grid{gx, gy};
                for ci = 1:numel(cand)
                    if inpolygon(x, y, polys(cand(ci)).X, polys(cand(ci)).Y)
                        in(qi) = true;
                        break;
                    end
                end
            end
        end

        function curve_ll = overshootTurn(obj, p0_m, d0, p1_m, d1, step_m)
            % Bounded-curvature sweep from p0 (metres, heading d0) to p1 (heading
            % d1): the shortest Dubins path, tried from R_min down to 0.4*R_min,
            % the first that stays inside the water with the audit's bank
            % clearance is returned. 
            curve_ll = [];
            q0 = [p0_m, atan2(d0(2), d0(1))];
            q1 = [p1_m, atan2(d1(2), d1(1))];
            thr = obj.vessel_beam / 2 + obj.safety_margin_m;
            for f = [1.0, 0.8, 0.65, 0.5, 0.4]
                R = f * obj.R_min;
                [pts, ~, ok] = local_dubins(q0, q1, R, step_m);
                if ~ok || size(pts, 1) < 3
                    continue;
                end
                ll = pts(:, 1:2) ./ obj.bank_m_per_deg + obj.bank_anchor_lonlat;
                if ~isempty(obj.depare_bbox_mat) && ~all(obj.isInDepare(ll(:, 1), ll(:, 2)))
                    continue;
                end
                if ~isempty(obj.bank_seg_starts_m) && min(obj.clearanceAtPoints(ll)) < thr
                    continue;
                end
                curve_ll = ll(2:end-1, :);
                return;
            end
        end

        function obj = smoothArcsAtCorners(obj)
            % This function identifies junction points in the path and replaces sharp corners 
            % with circular arcs of radius R_min, or, where no inscribed arc fits the
            % legs, with a bounded-curvature overshoot sweep (overshootTurn). The new
            % points are integrated into the path by replacing the original corner.
            if obj.R_min <= 0 || size(obj.path_points, 1) < 3
                return;
            end
            % Every interior corner sharper than corner_min_deg. 
            n = size(obj.path_points, 1);
            Pm_all = (obj.path_points - obj.bank_anchor_lonlat) .* obj.bank_m_per_deg;
            interior = [];
            for i = 2:n-1
                a_in = Pm_all(i, :) - Pm_all(i-1, :);
                a_out = Pm_all(i+1, :) - Pm_all(i, :);
                la = norm(a_in); lb = norm(a_out);
                if la < eps || lb < eps
                    continue;
                end
                ang = acos(max(-1, min(1, dot(a_in / la, a_out / lb))));
                if ang > deg2rad(obj.corner_min_deg)
                    interior(end+1) = i; 
                end
            end
            if isempty(interior)
                return;
            end

            new_points = obj.path_points;
            new_depths = obj.path_depths;
            arc_step_m = 10;

            for k = numel(interior):-1:1
                corner_idx = interior(k);
                if corner_idx < 2 || corner_idx > size(new_points, 1) - 1
                    continue;
                end
                p_prev_m   = (new_points(corner_idx - 1, :) - obj.bank_anchor_lonlat) .* obj.bank_m_per_deg;
                p_corner_m = (new_points(corner_idx,     :) - obj.bank_anchor_lonlat) .* obj.bank_m_per_deg;
                p_next_m   = (new_points(corner_idx + 1, :) - obj.bank_anchor_lonlat) .* obj.bank_m_per_deg;
                d_in_raw  = p_corner_m - p_prev_m;
                d_out_raw = p_next_m   - p_corner_m;
                len_in  = norm(d_in_raw);
                len_out = norm(d_out_raw);
                if len_in < eps || len_out < eps
                    continue;
                end
                d_in  = d_in_raw  / len_in;
                d_out = d_out_raw / len_out;
                cos_a = max(-1, min(1, dot(d_in, d_out)));
                alpha = acos(cos_a);
                if alpha < deg2rad(1)
                    continue;
                end
                T = obj.R_min * tan(alpha / 2);

                % An arc of radius R_min needs T = R_min*tan(alpha/2) of straight
                % for rounding a corner
                last_kept_before = 0;
                for i = corner_idx - 1:-1:1
                    p_i_m = (new_points(i, :) - obj.bank_anchor_lonlat) .* obj.bank_m_per_deg;
                    if dot(p_corner_m - p_i_m, d_in) >= T
                        last_kept_before = i;
                        break;
                    end
                end
                n_now = size(new_points, 1);
                first_kept_after = 0;
                for i = corner_idx + 1:1:n_now
                    p_i_m = (new_points(i, :) - obj.bank_anchor_lonlat) .* obj.bank_m_per_deg;
                    if dot(p_i_m - p_corner_m, d_out) >= T
                        first_kept_after = i;
                        break;
                    end
                end
                if last_kept_before == 0 || first_kept_after == 0 || T > len_in || T > len_out
                    % The corner is too tight to fit an inscribed arc. Try a bounded-curvature sweep instead.
                    curve_ll = obj.overshootTurn(p_prev_m, d_in, p_next_m, d_out, arc_step_m);
                    if isempty(curve_ll)
                        continue;
                    end
                    nc = size(curve_ll, 1);
                    curve_depths = zeros(nc, 1);
                    for s = 1:nc
                        curve_depths(s) = obj.lookupDepth(curve_ll(s, :));
                    end
                    new_points = [new_points(1:corner_idx-1, :); curve_ll; new_points(corner_idx+1:end, :)];
                    new_depths = [new_depths(1:corner_idx-1);    curve_depths; new_depths(corner_idx+1:end)];
                    continue;
                end

                p_in_t_m  = p_corner_m - T * d_in;
                p_out_t_m = p_corner_m + T * d_out;

                cross_z = d_in(1) * d_out(2) - d_in(2) * d_out(1);
                if cross_z >= 0
                    n_in = [-d_in(2),  d_in(1)];
                else
                    n_in = [ d_in(2), -d_in(1)];
                end
                center_m = p_in_t_m + obj.R_min * n_in;

                v_in  = p_in_t_m  - center_m;
                v_out = p_out_t_m - center_m;
                theta_in  = atan2(v_in(2),  v_in(1));
                theta_out = atan2(v_out(2), v_out(1));
                if cross_z >= 0
                    d_theta = theta_out - theta_in;
                    if d_theta < 0
                        d_theta = d_theta + 2 * pi;
                    end
                else
                    d_theta = theta_out - theta_in;
                    if d_theta > 0
                        d_theta = d_theta - 2 * pi;
                    end
                end

                arc_length = abs(d_theta) * obj.R_min;
                n_arc = max(2, ceil(arc_length / arc_step_m));
                thetas = linspace(theta_in, theta_in + d_theta, n_arc)';
                arc_samples_m = center_m + obj.R_min * [cos(thetas), sin(thetas)];
                arc_samples_lonlat = arc_samples_m ./ obj.bank_m_per_deg + obj.bank_anchor_lonlat;

                % Reject the arc if any sample leaves the depare
                % polygon and keep the original corner instead.
               if ~isempty(obj.depare_bbox_mat) && ...
                        ~all(obj.isInDepare(arc_samples_lonlat(:, 1), arc_samples_lonlat(:, 2)))
                    continue;
                end

                arc_depths = zeros(n_arc, 1);
                for s = 1:n_arc
                    arc_depths(s) = obj.lookupDepth(arc_samples_lonlat(s, :));
                end

                new_points = [new_points(1:last_kept_before, :); arc_samples_lonlat; new_points(first_kept_after:end, :)];
                new_depths = [new_depths(1:last_kept_before);    arc_depths;          new_depths(first_kept_after:end)];
            end

            obj.path_points = new_points;
            obj.path_depths = new_depths;
        end

        function obj = auditPathClearance(obj)
            n = size(obj.path_points, 1);
            if n == 0
                obj.path_clearances = zeros(0, 1);
                return;
            end
            if isempty(obj.bank_seg_starts_m)
                obj.path_clearances = inf(n, 1);
                return;
            end

            obj.path_clearances = obj.clearanceAtPoints(obj.path_points);
            threshold = obj.vessel_beam / 2 + obj.safety_margin_m;

            % Audit the path by sampling along each leg at 5 m spacing, and warn if any sample falls below the threshold.
            [dense_pts, dense_leg] = obj.sampleAlongLegs(5);
            dense_c = obj.clearanceAtPoints(dense_pts);
            [min_c, di] = min(dense_c);
            if min_c < threshold
                warning('maps:planner:bankClearance', ...
                    ['Planned path has bank clearance %.2f m on leg %d of %d, ' ...
                     'below threshold %.2f m (vessel_beam/2 + safety_margin_m). ' ...
                     'Position [lon lat] = [%.6f %.6f].'], ...
                    min_c, dense_leg(di), max(1, n - 1), threshold, ...
                    dense_pts(di, 1), dense_pts(di, 2));
            end
        end

        function [pts, leg] = sampleAlongLegs(obj, step_m)
            % Points along every leg at roughly step_m spacing, plus the leg
            % index each sample came from. 
            P = obj.path_points;
            n = size(P, 1);
            if n < 2
                pts = P;
                leg = ones(n, 1);
                return;
            end
            Pm = (P - obj.bank_anchor_lonlat) .* obj.bank_m_per_deg;
            L = vecnorm(diff(Pm, 1, 1), 2, 2);
            max_samples = 50;
            ptCells = cell(n - 1, 1);
            legCells = cell(n - 1, 1);
            for k = 1:n-1
                ns = max(2, min(max_samples, ceil(L(k) / step_m) + 1));
                t = linspace(0, 1, ns).';
                ptCells{k} = P(k, :) + t .* (P(k+1, :) - P(k, :));
                legCells{k} = repmat(k, ns, 1);
            end
            pts = vertcat(ptCells{:});
            leg = vertcat(legCells{:});
        end

        function clearances = clearanceAtPoints(obj, pts)
            % Distance from each point to the nearest bank segment, via the
            % precomputed spatial grid. 
            m = size(pts, 1);
            clearances = inf(m, 1);
            if isempty(obj.bank_seg_starts_m) || m == 0
                return;
            end

            starts_m = obj.bank_seg_starts_m;
            sv = obj.bank_seg_v;
            sl = obj.bank_seg_lsq;
            anchor = obj.bank_anchor_lonlat;
            m_deg = obj.bank_m_per_deg;
            g_cs = obj.bank_grid_cell_size;
            g_origin = obj.bank_grid_origin;
            g_dims = obj.bank_grid_dims;
            grid = obj.bank_grid;
            sr = 3;

            for k = 1:m
                p_m = (pts(k, :) - anchor) .* m_deg;
                cx = floor((p_m(1) - g_origin(1)) / g_cs) + 1;
                cy = floor((p_m(2) - g_origin(2)) / g_cs) + 1;
                cx_lo = max(1, cx-sr); cx_hi = min(g_dims(1), cx+sr);
                cy_lo = max(1, cy-sr); cy_hi = min(g_dims(2), cy+sr);
                sub = grid(cx_lo:cx_hi, cy_lo:cy_hi);
                idx = [sub{:}];
                if isempty(idx)
                    continue;
                end
                w = p_m - starts_m(idx, :);
                t = sum(w .* sv(idx, :), 2) ./ sl(idx);
                t = max(0, min(1, t));
                proj = starts_m(idx, :) + t .* sv(idx, :);
                clearances(k) = min(vecnorm(p_m - proj, 2, 2));
            end
        end

        function tf = leg_is_navigable(obj, p, q)
            % True if the straight leg p->q lies inside the water polygon.
            verts = obj.nav_polygon;
            if isempty(verts); verts = obj.polygon; end
            if isempty(verts); tf = true; return; end
            % Sample the leg at three points: start, midpoint, end. If any of those
            % are outside the water polygon, the leg is not navigable. If all three
            % are inside, sample more finely to be sure.    
            t3 = [0; 0.5; 1];
            leg3 = p + t3 .* (q - p);
            if ~all(inpolygon(leg3(:,1), leg3(:,2), verts(:,1), verts(:,2)))
                tf = false;
                return;
            end
            t = linspace(0, 1, 9).';
            leg = p + t .* (q - p);
            tf = all(inpolygon(leg(:,1), leg(:,2), verts(:,1), verts(:,2)));
        end

        function idx = pick_navigable_node(obj, p, cand)
            % Pick the first candidate node whose straight leg from p lies inside
            % the water polygon. If none, return the first candidate.
            idx = cand(1);
            verts = obj.nav_polygon;
            if isempty(verts); verts = obj.polygon; end
            if isempty(verts); return; end
            t = linspace(0, 1, 15).';
            for c = cand(:).'
                q = obj.all_points(c, :);
                leg = p + t .* (q - p);
                if all(inpolygon(leg(:,1), leg(:,2), verts(:,1), verts(:,2)))
                    idx = c;
                    return;
                end
            end
        end

        function in_polygon = is_point_inside_polygon(obj, given_point)
            % Check if a given point is inside the polygon defined by obj.polygon 
            verts = obj.polygon;
            in_polygon = inpolygon(given_point(1), given_point(2), verts(:,1), verts(:,2));
        end

        function in_polygon_land = is_point_inside_polygon_land(obj, given_point)
            verts_land = obj.polygon_land;
            in_polygon_land = inpolygon(given_point(1), given_point(2), verts_land(:,1), verts_land(:,2));
        end
    end
end

function Vd = decimate_rings(V, stride)
% This function decimates a set of rings (with NaN separators) by keeping every stride-th point, but always keeping the first and last point of each ring.
    Vd = V;
    if isempty(V) || stride <= 1; return; end
    brk = [0; find(any(isnan(V), 2)); size(V, 1) + 1];
    chunks = {};
    for L = 1:numel(brk) - 1
        ring = V(brk(L) + 1 : brk(L + 1) - 1, :);
        if size(ring, 1) < 4; continue; end
        keep = unique([1:stride:size(ring, 1), size(ring, 1)]);
        if numel(keep) < 4; keep = 1:size(ring, 1); end
        chunks{end + 1} = [ring(keep, :); NaN, NaN]; 
    end
    if ~isempty(chunks); Vd = vertcat(chunks{:}); end
end

function [r, root] = local_uf_find(root, x)
% Union-find root with path compression.
    r = x;
    while root(r) ~= r
        r = root(r);
    end
    while root(x) ~= r
        nxt = root(x);
        root(x) = r;
        x = nxt;
    end
end

function [f, stamp] = local_graph_cache_file(pm, params)
% Cache path and version stamp for a built planner graph. f is '' if the
% cache folder cannot be used, in which case caching is silently skipped.
    f = '';
    stamp = '';
    try
        here = fileparts(mfilename('fullpath'));
        d = fullfile(here, '.plannercache');
        if ~isfolder(d); mkdir(d); end
        me = dir([mfilename('fullpath') '.m']);
        stamp = sprintf('v%d:%.6f', me.bytes, me.datenum);
        key = [stamp '#' sprintf('%.17g,', params) '#' local_pm_digest(pm)];
        f = fullfile(d, sprintf('graph_%s.mat', local_key_hash(key)));
    catch
        f = '';
        stamp = '';
    end
end

function local_prune_stale_graphs(folder, keepFile, stamp)
% This function deletes any cached planner graph files in the given folder 
% that do not match the provided stamp, except for the file specified by keepFile.
% It is used to clean up old cache files that are no longer relevant.
    if isempty(folder) || isempty(stamp); return; end
    d = dir(fullfile(folder, 'graph_*.mat'));
    for i = 1:numel(d)
        f = fullfile(folder, d(i).name);
        if strcmp(f, keepFile)
            continue
        end
        try
            vars = whos('-file', f);
            if any(strcmp({vars.name}, 'cacheStamp'))
                S = load(f, 'cacheStamp');
                if strcmp(S.cacheStamp, stamp)
                    continue
                end
            end
            delete(f);
            fprintf('Planner graph cache: pruned unreachable %s%s', d(i).name, newline);
        catch
            % Locked, read-only or unreadable: leave it alone.
        end
    end
end

function s = local_pm_digest(pm)
% This function computes a digest string for the polygon map (pm) structure, which includes
% the name, number of points, lines, polygons, and other relevant information for each polygon in the map.
% The digest is used to uniquely identify the state of the polygon map for caching purposes.
    parts = cell(1, numel(pm));
    for i = 1:numel(pm)
        P = pm(i).polygons;
        if isa(P, 'polyshape') && ~isempty(P.Vertices)
            pv = [P.NumRegions, P.NumHoles, size(P.Vertices, 1), area(P)];
        else
            pv = [0, 0, 0, 0];
        end
        sp = size(pm(i).points); sl = size(pm(i).lines);
        parts{i} = sprintf('%s|%d,%d|%d,%d|%d,%d,%d,%.17g|%d;', ...
            char(string(pm(i).name)), sp(1), sp(2), sl(1), sl(2), ...
            pv(1), pv(2), pv(3), pv(4), numel(pm(i).info));
    end
    s = strjoin(parts, '');
end

function h = local_key_hash(s)
% djb2 over the key string, in double arithmetic (uint32 saturates in MATLAB).
    x = 5381;
    for k = 1:numel(s)
        x = mod(x * 33 + double(s(k)), 4294967296);
    end
    h = lower(dec2hex(x, 8));
end

function [pts, Ltot, ok] = local_dubins(q0, q1, rho, step)
% Shortest bounded-curvature path from pose q0 = [x y theta] to q1 with minimum
% turning radius rho, sampled every ~step metres. 
    dx = q1(1) - q0(1); dy = q1(2) - q0(2);
    d = hypot(dx, dy) / rho;
    th = atan2(dy, dx);
    a = mod(q0(3) - th, 2*pi); b = mod(q1(3) - th, 2*pi);
    ca = cos(a); sa = sin(a); cb = cos(b); sb = sin(b); cab = cos(a - b);
    best = inf; bseg = []; btype = '';
    tmp = 2 + d^2 - 2*cab + 2*d*(sa - sb);                       % LSL
    if tmp >= 0
        t1 = atan2(cb - ca, d + sa - sb);
        s = [mod(-a + t1, 2*pi), sqrt(tmp), mod(b - t1, 2*pi)];
        if sum(s) < best, best = sum(s); bseg = s; btype = 'LSL'; end
    end
    tmp = 2 + d^2 - 2*cab + 2*d*(sb - sa);                       % RSR
    if tmp >= 0
        t1 = atan2(ca - cb, d - sa + sb);
        s = [mod(a - t1, 2*pi), sqrt(tmp), mod(-b + t1, 2*pi)];
        if sum(s) < best, best = sum(s); bseg = s; btype = 'RSR'; end
    end
    tmp = -2 + d^2 + 2*cab + 2*d*(sa + sb);                      % LSR
    if tmp >= 0
        p = sqrt(tmp);
        t2 = atan2(-ca - cb, d + sa + sb) - atan2(-2, p);
        s = [mod(-a + t2, 2*pi), p, mod(-mod(b, 2*pi) + t2, 2*pi)];
        if sum(s) < best, best = sum(s); bseg = s; btype = 'LSR'; end
    end
    tmp = d^2 - 2 + 2*cab - 2*d*(sa + sb);                       % RSL
    if tmp >= 0
        p = sqrt(tmp);
        t2 = atan2(ca + cb, d - sa - sb) - atan2(2, p);
        s = [mod(a - t2, 2*pi), p, mod(b - t2, 2*pi)];
        if sum(s) < best, best = sum(s); bseg = s; btype = 'RSL'; end
    end
    tmp = (6 - d^2 + 2*cab + 2*d*(sa - sb)) / 8;                 % RLR
    if abs(tmp) <= 1
        p = mod(2*pi - acos(tmp), 2*pi);
        tt = mod(a - atan2(ca - cb, d - sa + sb) + p/2, 2*pi);
        s = [tt, p, mod(a - b - tt + p, 2*pi)];
        if sum(s) < best, best = sum(s); bseg = s; btype = 'RLR'; end
    end
    tmp = (6 - d^2 + 2*cab + 2*d*(sb - sa)) / 8;                 % LRL
    if abs(tmp) <= 1
        p = mod(2*pi - acos(tmp), 2*pi);
        tt = mod(-a + atan2(-ca + cb, d + sa - sb) + p/2, 2*pi);
        s = [tt, p, mod(mod(b, 2*pi) - a - tt + p, 2*pi)];
        if sum(s) < best, best = sum(s); bseg = s; btype = 'LRL'; end
    end
    ok = isfinite(best);
    if ~ok
        pts = []; Ltot = inf;
        return;
    end
    Ltot = best * rho;
    n = max(3, ceil(Ltot / step) + 1);
    ss = linspace(0, best, n);
    pts = zeros(n, 3);
    for i = 1:n
        pts(i, :) = local_dubins_point(q0, bseg, btype, rho, ss(i));
    end
end

function q = local_dubins_point(q0, seg, type, rho, s)
% Pose after normalised arc length s along a Dubins word.
    q = [0, 0, q0(3)];
    remaining = s;
    for k = 1:3
        if remaining <= 0, break; end
        take = min(remaining, seg(k));
        q = local_dubins_move(q, type(k), take);
        remaining = remaining - take;
    end
    q(1:2) = q(1:2) * rho + q0(1:2);
end

function q = local_dubins_move(q, c, len)
    th = q(3);
    switch c
        case 'L'
            q = [q(1) + sin(th + len) - sin(th), q(2) - cos(th + len) + cos(th), th + len];
        case 'R'
            q = [q(1) - sin(th - len) + sin(th), q(2) + cos(th - len) - cos(th), th - len];
        otherwise
            q = [q(1) + len * cos(th), q(2) + len * sin(th), th];
    end
end
