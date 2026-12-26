classdef sbmpc < colav
    properties (Constant, Hidden)
        default_D_CLOSE_ = 60 % distance for a nearby obstacle [m] 
        default_D_SAFE_ = 5 % minimum hull-to-hull gap to other ships [m]

        default_KAPPA_ = 7.0 % cost function parameter
        default_PHI_AH_ = deg2rad(68.5) % colregs angle - ahead [deg]
        default_PHI_OT_ = deg2rad(68.5) % colregs angle - overtaken [deg]
        default_PHI_HO_ = deg2rad(22.5) % colregs angle - head on [deg]
        default_PHI_CR_ = deg2rad(68.5) % colregs angle - crossing [deg]

        default_K_COLL_ = 0.5 % cost scaling factor
        default_P_ = 1.0 % weights the importance of time until the event of collision occurs
        default_Q_ = 4.0 % exponent to satisfy colregs rule 16

        default_K_P_ = 2.5 % cost function parameter
        default_K_CHI_SB_ = 0.5 % cost function parameter
        default_K_CHI_P_ = 8.5 % cost function parameter
        default_K_DP_ = 2.0 % cost function parameter
        default_K_DCHI_SB_ = 0 % cost function parameter
        default_K_DCHI_P_ = 0 % cost function parameter

        default_Chi_ca_ = deg2rad([-90.0, -75.0, -60.0, -45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0, 60.0, 75.0, 90.0]) % control behaviors - course offset [deg]
        default_U_ca_ = [0, 0.5, 1.0]  % control behaviors - speed factor
    end

    properties
        tuning_param % tuning parameters
        boundary_xy_enu      % depare boundary, decimated, as Nx2 vertices with NaN row separators
        boundary_edges       % boundary_xy_enu as edges [x1 y1 x2 y2], used by the land check
        land_check_stride = 5  % test every Nth ownship_traj sample for in-water
        update_stride = 5      % main loop calls run_sbmpc once every Nth simulation step
        boundary_decim_stride = 2 % keep every Nth depare boundary vertex for the per-step land check
        bank_safety_margin = 8 % depare boundary is inset by this many metres when caching, so COLAV stays this far from the actual bank
        hull_half = [21.25, 2.525] % half length (including the bow) and half beam of both ships [m]
        lane_margin = 2.5      % extra starboard shift for path-tracking error [m]
        lane_slope = 1/20      % steepest sideways shift per metre along the route
        lane_room = 5          % extra room kept between the shifted route and the inset boundary [m]
        turn = struct('err_full', 0.28, 'rate_gain', 5, 'r_max', deg2rad(6), 'T_r', 14, 'slip', 7, ...
            'drag', 4, 'T_U', 120, 'U_ref', 3.3, 'rudder_max', 34, 'rudder_rate', 5) % barge turning model, fitted to simulated turns
        ts_routes = {}         % planned routes [x y] of the other ships, in the order of x_ts (empty: predicted)
        fairway = zeros(0, 2)  % charted waterway axes [x y], NaN separated, used to predict unshared routes
        land_weight = 150      % cost of predicted time near a bank, while already off the route to avoid a ship
        gap_buffer = 1.3       % plan for this many times D_SAFE_, to absorb prediction errors
        guess_growth = 0.6     % extra gap per second of look-ahead to a ship not sailing along a known line [m/s]
        use_parallel = false % set true at construction iff Parallel Computing Toolbox is licensed
    end
    
    methods
        function sbmpcObj = sbmpc(T, dt, varargin)
            % Creates an instance of the sbmpc class.
            % sbmpcObj = sbmpc(T, dt, varargin)
            %
            % INPUTS:
            %       T -> Prediction time horizon of the algorithm in
            %            seconds.
            %            scalar | double
            %       dt -> Prediction sample time of the algorithm in
            %             seconds.
            %             scalar | double
            %       optional -> Name-value arguments for the tuning
            %                   parameters of the SBMPC algorithm.
            %

            p = inputParser;
            p.KeepUnmatched = true;
            % tuning parameters
            addParameter(p, 'D_CLOSE_', sbmpc.default_D_CLOSE_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'D_SAFE_', sbmpc.default_D_SAFE_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'KAPPA_', sbmpc.default_KAPPA_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'PHI_AH_', sbmpc.default_PHI_AH_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'PHI_OT_', sbmpc.default_PHI_OT_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'PHI_HO_', sbmpc.default_PHI_HO_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'PHI_CR_', sbmpc.default_PHI_CR_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'K_COLL_', sbmpc.default_K_COLL_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'P_', sbmpc.default_P_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'Q_', sbmpc.default_Q_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'K_P_', sbmpc.default_K_P_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'K_CHI_SB_', sbmpc.default_K_CHI_SB_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'K_CHI_P_', sbmpc.default_K_CHI_P_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'K_DP_', sbmpc.default_K_DP_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'K_DCHI_SB_', sbmpc.default_K_DCHI_SB_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'K_DCHI_P_', sbmpc.default_K_DCHI_P_, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'Chi_ca_', sbmpc.default_Chi_ca_, @(x) validateattributes(x, {'double'}, {'vector'}));
            addParameter(p, 'U_ca_', sbmpc.default_U_ca_, @(x) validateattributes(x, {'double'}, {'vector'}));
            
            % internal vessel model parameters
            addParameter(p, 'T_chi', sbmpc.default_T_chi);
            addParameter(p, 'T_U', sbmpc.default_T_U);
            parse(p, varargin{:});

            sbmpcObj = sbmpcObj@colav(T, dt, 'T_chi', p.Results.T_chi, 'T_U', p.Results.T_U);
            sbmpcObj.tuning_param = struct(...
                'D_CLOSE_', p.Results.D_CLOSE_,...
                'D_SAFE_', p.Results.D_SAFE_,...
                'KAPPA_', p.Results.KAPPA_,...
                'PHI_AH_', p.Results.PHI_AH_,...
                'PHI_OT_', p.Results.PHI_OT_,...
                'PHI_HO_', p.Results.PHI_HO_,...
                'PHI_CR_', p.Results.PHI_CR_,...
                'K_COLL_', p.Results.K_COLL_,...
                'P_', p.Results.P_,...
                'Q_', p.Results.Q_,...
                'K_P_', p.Results.K_P_,...
                'K_CHI_SB_', p.Results.K_CHI_SB_,...
                'K_CHI_P_', p.Results.K_CHI_P_,...
                'K_DP_', p.Results.K_DP_,...
                'K_DCHI_SB_', p.Results.K_DCHI_SB_,...
                'K_DCHI_P_', p.Results.K_DCHI_P_,...
                'Chi_ca_', p.Results.Chi_ca_,...
                'U_ca_', p.Results.U_ca_);

            sbmpcObj.use_parallel = false;
        end
        function self = set_depare_polyshape(self, polyshape_wgs84, lat0, lon0)
            % Cache the depare polygon in the same ENU frame as the
            % ownship state. 
            if isempty(polyshape_wgs84) || isempty(polyshape_wgs84.Vertices)
                self.boundary_xy_enu = zeros(0, 2);
                self.boundary_edges = zeros(0, 4);
                return;
            end
            verts_lonlat = polyshape_wgs84.Vertices;
            n = size(verts_lonlat, 1);
            verts_enu = nan(n, 2);
            wgs84 = wgs84Ellipsoid;
            for k = 1:n
                if any(isnan(verts_lonlat(k, :)))
                    continue;
                end
                [xE, yN, ~] = geodetic2enu(verts_lonlat(k, 2), verts_lonlat(k, 1), 0, lat0, lon0, 0, wgs84);
                verts_enu(k, :) = [xE, yN];
            end

            % Decimate the boundary vertices to speed up the land check
            stride = max(1, self.boundary_decim_stride);
            nan_mask = any(isnan(verts_enu), 2);
            keep_mask = (mod((1:n)', stride) == 1) | nan_mask;
            decimated = verts_enu(keep_mask, :);
            warn_simp = warning('off', 'MATLAB:polyshape:repairedBySimplify');
            warn_b3 = warning('off', 'MATLAB:polyshape:boundary3Points');
            clean_poly = polyshape(decimated);
            if self.bank_safety_margin > 0
                inset_poly = polybuffer(clean_poly, -self.bank_safety_margin);
                if ~isempty(inset_poly.Vertices)
                    clean_poly = inset_poly;
                end
            end
            warning(warn_b3);
            warning(warn_simp);
            self.boundary_xy_enu = clean_poly.Vertices;
            self.boundary_edges = sbmpc.ringEdges(self.boundary_xy_enu);
        end

        function self = set_fairway(self, lines_lonlat, lat0, lon0)
            % Store the charted waterway axes (2 x n, lon/lat, NaN separated) in the ENU frame.
            if isempty(lines_lonlat); return; end
            [xE, yN] = geodetic2enu(lines_lonlat(2, :), lines_lonlat(1, :), 0, lat0, lon0, 0, wgs84Ellipsoid);
            self.fairway = [xE(:), yN(:)];
        end
        function [wp, shift] = starboard_route(self, wp)
            % Shift a route [x y] to its own starboard side, as far as needed for D_SAFE_ and the banks allow.
            shift_max = self.hull_half(2) + self.tuning_param.D_SAFE_ / 2 + self.lane_margin;
            n = size(wp, 1);
            shift = zeros(n, 1);
            if n < 3 || isempty(self.boundary_edges); return; end
            seg = diff(wp);
            len = vecnorm(seg, 2, 2);
            nrm = [seg(:, 2), -seg(:, 1)] ./ max(len, eps);
            nrm = [nrm(1, :); nrm(1:end-1, :) + nrm(2:end, :); nrm(end, :)];
            nrm = nrm ./ max(vecnorm(nrm, 2, 2), eps);
            steps = 0:0.5:shift_max;
            for k = 2:n-1
                reach = steps + self.lane_room;
                inside = self.insideBoundary(wp(k, 1) + reach * nrm(k, 1), wp(k, 2) + reach * nrm(k, 2));
                shift(k) = steps(max(1, find([~inside, true], 1) - 1));
            end
            s = [0; cumsum(len)];
            shift = min(shift.' + self.lane_slope * abs(s - s.'), [], 2);
            wp = wp + shift .* nrm;
        end
        function [chi_c, U_c, chi_m, U_m] = run_sbmpc(self, x, chi_d, U_d, chi_m_last, U_m_last, x_ts, route, los, rudder)
            % Calculate the modifications for the course angle and speed
            % commands from the guidance controller.
            %
            % [chi_c, U_c, chi_m, U_m] = run_sbmpc(x, chi_d, U_d, chi_m_last, U_m_last, x_ts)
            %
            % INPUTS:
            %       x -> own-ship state [u, v, r, x, y, psi]
            %            size (1 x 6) | vector | double
            %       chi_d -> course angle command from the guidance
            %                controller
            %                scalar | double
            %       U_d -> speed command from the guidance controller
            %              scalar | double
            %       chi_m_last -> course modification from the SBMPC at the
            %                     previous time step.
            %                     scalar | double
            %       U_m_last -> speed modification from the SBMPC at the
            %                   previous time step
            %                   scalar | double
            %       x_ts -> target-ship states:
            %               [x_n, y_n, chi_n, U_n] where n is the vessel ID
            %               size (: x 4) | matrix | double
            %       route -> (optional) own route [x, y]; predictions then follow the waterway
            %       los -> LOSguidance object used to follow the route
            %       rudder -> own rudder angle [deg]
            %

            validateattributes(x, {'double'}, {'vector', 'ncols', 6})
            validateattributes(chi_d, {'double'}, {'scalar'})
            validateattributes(U_d, {'double'}, {'scalar'})
            validateattributes(chi_m_last, {'double'}, {'scalar'})
            validateattributes(U_m_last, {'double'}, {'scalar'})
            validateattributes(x_ts, {'double'}, {'2d', 'ncols', 6})

            state = [x(4), x(5), x(6), sqrt(x(1)^2+x(2)^2)]; % x = [x, y, chi, U]

            n_samples = utils.getNumSamples(self.dt, self.T);
            Chi_ca_ = self.tuning_param.Chi_ca_;
            U_ca_ = self.tuning_param.U_ca_;

            % Pre-compute target-ship trajectories once.
            num_ts = size(x_ts, 1);
            ts_trajs = cell(num_ts, 1);
            oncoming = false;
            for idx = 1:num_ts
                state_ts = [x_ts(idx, 4), x_ts(idx, 5), x_ts(idx, 6), sqrt(x_ts(idx, 1)^2 + x_ts(idx, 2)^2)];
                if nargin > 7
                    oncoming = oncoming || cos(x(6) - x_ts(idx, 6)) < 0;
                    if idx <= numel(self.ts_routes)
                        ts_traj = self.routeTrajs(state_ts, 0, state_ts(4), self.ts_routes{idx}, los, n_samples, x_ts(idx, 3));
                        ts_trajs{idx} = squeeze(ts_traj(1, 1:n_samples, :));
                    else
                        ts_trajs{idx} = self.predictTraj(state_ts, x_ts(idx, 3), route, n_samples);
                    end
                else
                    ts_trajs{idx} = self.calcVesselTraj(state_ts, state_ts(3:4), self.dt, n_samples);
                end
            end

            n_chi = length(Chi_ca_);
            n_U = length(U_ca_);
            n_cand = n_chi * n_U;

            % Build the per-candidate control matrix in row-major order
            % (candidate k = (i-1)*n_U + j).
            controls = zeros(n_cand, 2);
            chi_ca_per_cand = zeros(n_cand, 1);
            U_ca_per_cand = zeros(n_cand, 1);
            for i = 1:n_chi
                base = (i - 1) * n_U;
                for j = 1:n_U
                    k = base + j;
                    controls(k, :) = [chi_d + Chi_ca_(i), U_d * U_ca_(j)];
                    chi_ca_per_cand(k) = Chi_ca_(i);
                    U_ca_per_cand(k) = U_ca_(j);
                end
            end

            % Vectorised RK4: propagate all candidate trajectories in
            % one batched pass
            states_init = repmat(state, n_cand, 1);
            if nargin > 7
                all_trajs = self.routeTrajs(states_init, chi_ca_per_cand, controls(:, 2), route, los, n_samples, x(3), rudder);
            else
                all_trajs = self.calcVesselTrajsBatch(states_init, controls, self.dt, n_samples);
            end

            costs = inf(n_cand, 1);
            land = self.landFraction(all_trajs);
            if self.use_parallel
                parfor k = 1:n_cand
                    ownship_traj = squeeze(all_trajs(k, :, :));
                    costs(k) = self.computeCostFromTraj(ownship_traj, ...
                        chi_d, U_d, chi_ca_per_cand(k), U_ca_per_cand(k), ...
                        chi_m_last, U_m_last, ts_trajs, num_ts, n_samples);
                end
            else
                for k = 1:n_cand
                    ownship_traj = squeeze(all_trajs(k, :, :));
                    costs(k) = self.computeCostFromTraj(ownship_traj, ...
                        chi_d, U_d, chi_ca_per_cand(k), U_ca_per_cand(k), ...
                        chi_m_last, U_m_last, ts_trajs, num_ts, n_samples);
                end
            end

            % Grounding outranks every other cost: no deviation may leave the water more than following the route does.
            nominal = chi_ca_per_cand == 0 & U_ca_per_cand == 1;
            if any(nominal)
                costs(land > min(land(nominal))) = inf;
            else
                costs(land > min(land)) = inf;
            end
            if nargin > 7 && chi_m_last ~= 0
                costs = costs + self.land_weight * (land - min(land));
            end
            % Meeting ships keep to starboard, so neither may turn to port.
            costs(oncoming & chi_ca_per_cand > 0) = inf;
            [~, k_star] = min(costs);
            i_star = ceil(k_star / n_U);
            j_star = k_star - (i_star - 1) * n_U;
            chi_m = Chi_ca_(i_star);
            U_m = U_ca_(j_star);
            chi_c = utils.wrap_angle_to_pmpi(chi_d + chi_m);
            U_c = U_d * U_m;
        end
    end
    methods (Static, Hidden)
        function seg = nearSegments(route, p)
            % Route segments [x y dx dy course distance] within 500 m of p, or the nearest one.
            d = diff(route);
            s = [0; cumsum(vecnorm(d, 2, 2))];
            seg = [route(1:end-1, :), d, atan2(d(:, 2), d(:, 1)), s(1:end-1)];
            seg = seg(vecnorm(d, 2, 2) > 0, :);
            r = vecnorm(seg(:, 1:2) + seg(:, 3:4) / 2 - p, 2, 2);
            seg = seg(r <= max(500, min(r)), :);
        end
        function [alpha, e, ahead] = routeCourse(seg, p, lead)
            % Course of the nearest route segment, signed offset to port of it and the course lead metres ahead, per point.
            rx = p(:, 1) - seg(:, 1).';
            ry = p(:, 2) - seg(:, 2).';
            t = (rx .* seg(:, 3).' + ry .* seg(:, 4).') ./ sum(seg(:, 3:4).^2, 2).';
            t = min(max(t, 0), 1);
            [~, j] = min((rx - t .* seg(:, 3).').^2 + (ry - t .* seg(:, 4).').^2, [], 2);
            alpha = seg(j, 5);
            e = -(p(:, 1) - seg(j, 1)) .* sin(alpha) + (p(:, 2) - seg(j, 2)) .* cos(alpha);
            if nargout > 2
                along = (p(:, 1) - seg(j, 1)) .* cos(alpha) + (p(:, 2) - seg(j, 2)) .* sin(alpha);
                ahead = seg(max(1, sum(seg(:, 6).' <= seg(j, 6) + along + lead, 2)), 5);
            end
        end
        function edges = ringEdges(verts)
            % Closed-ring edges [x1 y1 x2 y2] of a NaN-separated vertex list.
            edges = zeros(0, 4);
            if isempty(verts); return; end
            sep = [0; find(any(isnan(verts), 2)); size(verts, 1) + 1];
            rings = cell(numel(sep) - 1, 1);
            for r = 1:numel(rings)
                v = verts(sep(r)+1:sep(r+1)-1, :);
                rings{r} = [v, circshift(v, -1, 1)];
            end
            edges = vertcat(rings{:});
        end
        function gap = hullGap(a, b, half)
            % Gap between two equal rectangular hulls per row of poses [x y psi]; negative when they overlap.
            d = b(:, 1:2) - a(:, 1:2);
            axes_ = [a(:, 3), a(:, 3) + pi/2, b(:, 3), b(:, 3) + pi/2];
            reach = @(psi) half(1) * abs(cos(axes_ - psi)) + half(2) * abs(sin(axes_ - psi));
            sep = max(abs(d(:, 1) .* cos(axes_) + d(:, 2) .* sin(axes_)) - reach(a(:, 3)) - reach(b(:, 3)), [], 2);
            gap = min(sbmpc.cornerGap(a, b, half), sbmpc.cornerGap(b, a, half));
            gap(sep <= 0) = sep(sep <= 0);
        end
        function gap = cornerGap(a, b, half)
            % Smallest distance from the corners of hull b to hull a.
            cx = half(1) * [1 1 -1 -1];
            cy = half(2) * [1 -1 -1 1];
            px = b(:, 1) + cos(b(:, 3)) * cx - sin(b(:, 3)) * cy - a(:, 1);
            py = b(:, 2) + sin(b(:, 3)) * cx + cos(b(:, 3)) * cy - a(:, 2);
            along = abs(px .* cos(a(:, 3)) + py .* sin(a(:, 3))) - half(1);
            across = abs(py .* cos(a(:, 3)) - px .* sin(a(:, 3))) - half(2);
            gap = min(hypot(max(along, 0), max(across, 0)), [], 2);
        end
    end
    methods (Hidden)
        function trajs = routeTrajs(self, states, chi_off, U_cmd, route, los, n_samples, r, rudder)
            % Predict own-ship candidates: LOS with a course offset for n_samples, then as long again back to the route.
            trajs = zeros(size(states, 1), 2 * n_samples, 4);
            trajs(:, 1, :) = states;
            seg = sbmpc.nearSegments(route, states(1, 1:2));
            p = self.turn;
            if nargin < 9
                rudder = r / p.r_max * p.rudder_max;
            end
            r = repmat(r, size(states, 1), 1);
            q = repmat(max(min(rudder / p.rudder_max, 1), -1), size(states, 1), 1);
            dq = self.dt * p.rudder_rate / p.rudder_max;
            for idx = 2:2*n_samples
                [~, e, ahead] = sbmpc.routeCourse(seg, states(:, 1:2), los.lead);
                err = utils.wrap_angle_diff_to_pmpi(ahead - atan(los.K_p * e) + chi_off * (idx <= n_samples), states(:, 3));
                q = q + max(min(max(min((err - p.rate_gain * r) / p.err_full, 1), -1) - q, dq), -dq);
                r = r + self.dt * (p.r_max * q .* states(:, 4) / p.U_ref - r) / p.T_r;
                U = states(:, 4) + self.dt * ((U_cmd - states(:, 4)) / p.T_U - p.drag * states(:, 4) .* r.^2);
                psi = states(:, 3) + self.dt * r;
                course = psi - p.slip * r;
                states = [states(:, 1:2) + self.dt * U .* [cos(course), sin(course)], psi, U];
                trajs(:, idx, :) = states;
            end
        end
        function traj = predictTraj(self, state, r, route, n_samples)
            % Predict a ship with an unknown route: along the charted axis or own route it follows, else on its course.
            % Column 5 of traj is the extra gap to plan for.
            lines = {self.fairway, route};
            reach = [20, self.tuning_param.D_CLOSE_];
            follows = false;
            for k = 1:2
                if follows || size(lines{k}, 1) < 2; continue; end
                seg = sbmpc.nearSegments(lines{k}, state(1:2));
                [alpha, e] = sbmpc.routeCourse(seg, state(1:2));
                rel = utils.wrap_angle_to_pmpi(state(3) - alpha);
                follows = abs(e) < reach(k) && abs(sin(rel)) < 0.5;
            end
            along = pi * (cos(rel) < 0);
            rel = utils.wrap_angle_to_pmpi(rel - along);
            traj = repmat([state, 0], n_samples, 1);
            doubt = max(~follows, min(2 * abs(sin(rel)), 1));
            traj(:, 5) = doubt * self.guess_growth * self.dt * (0:n_samples-1);
            for idx = 2:n_samples
                decay = exp(-(idx - 1) * self.dt / self.turn.T_r);
                if follows
                    traj(idx, 3) = sbmpc.routeCourse(seg, traj(idx-1, 1:2)) + along + rel * decay;
                else
                    traj(idx, 3) = traj(idx-1, 3) + self.dt * r * decay;
                end
                traj(idx, 1:2) = traj(idx-1, 1:2) + self.dt * state(4) * [cos(traj(idx, 3)), sin(traj(idx, 3))];
            end
        end
        function land = landFraction(self, trajs)
            % Fraction of samples with bow, midship or stern outside the inset depare, per candidate (even-odd ray test).
            land = zeros(size(trajs, 1), 1);
            if isempty(self.boundary_edges); return; end
            idx = 1:self.land_check_stride:size(trajs, 2);
            along = self.hull_half(1) * [0, 1, -1];
            px = reshape(trajs(:, idx, 1), [], 1) + reshape(cos(trajs(:, idx, 3)), [], 1) * along;
            py = reshape(trajs(:, idx, 2), [], 1) + reshape(sin(trajs(:, idx, 3)), [], 1) * along;
            in_water = reshape(self.insideBoundary(px(:).', py(:).'), size(px));
            land = mean(~reshape(all(in_water, 2), [], numel(idx)), 2);
        end
        function in_water = insideBoundary(self, px, py)
            % Even-odd test of row vectors of points against the inset depare boundary.
            E = self.boundary_edges;
            E = E(max(E(:, 2), E(:, 4)) >= min(py) & min(E(:, 2), E(:, 4)) <= max(py) & ...
                  max(E(:, 1), E(:, 3)) >= min(px), :);
            crosses = (E(:, 2) > py) ~= (E(:, 4) > py) & ...
                px < E(:, 1) + (py - E(:, 2)) .* (E(:, 3) - E(:, 1)) ./ (E(:, 4) - E(:, 2));
            in_water = mod(sum(crosses, 1), 2) == 1;
        end
        function cost = computeCostFromTraj(self, ownship_traj, chi_d, U_d, chi_ca, U_ca, chi_m_last, U_m_last, ts_trajs, num_ts, n_samples)
            % Collision + COLREGS + maneuvering cost of one candidate trajectory.
            cost_i_max = -1;
            for idx = 1:num_ts
                targetship_traj = ts_trajs{idx};
                [~, ~, ~, ~, ~, ~, colregs_cost] = self.calc_cost_COLREGS(ownship_traj, targetship_traj, n_samples);
                [~, ~, collision_cost] = self.calc_cost_collision(ownship_traj, targetship_traj, self.dt, n_samples);
                cost_i = max(colregs_cost + collision_cost);
                if cost_i > cost_i_max
                    cost_i_max = cost_i;
                end
            end

            F = self.calc_cost_maneuvering(chi_d, U_d, chi_ca, U_ca, chi_m_last, U_m_last);
            cost = cost_i_max + F;
        end
        function F = calc_cost_maneuvering(self, chi_d, U_d, chi_m, U_m, chi_m_last, U_m_last)
            % INPUTS:
            %        chi_d -> desired course angle in radians
            %        U_d -> desired speed in m/s
            %        chi_m -> course angle modification
            %        U_m -> speed modification
            %        chi_m_last -> course modification at the previous time
            %                      iteration
            %        U_m_last -> speed modification at the previous time
            %                    iteration
            % OUTPUTS:
            %        F -> maneuvering cost
            %

            K_CHI_SB_ = self.tuning_param.K_CHI_SB_;
            K_CHI_P_ = self.tuning_param.K_CHI_P_;
            K_DCHI_SB_ = self.tuning_param.K_DCHI_SB_;
            K_DCHI_P_ = self.tuning_param.K_DCHI_P_;
            K_P_ = self.tuning_param.K_P_;
            K_DP_ = self.tuning_param.K_DP_;

            if chi_m + chi_d < chi_d
                K_CHI_ = K_CHI_SB_;
            elseif chi_m + chi_d > chi_d
                K_CHI_ = K_CHI_P_;
            else
                K_CHI_ = 0;
            end

            d_chi = chi_m - chi_m_last;
            if d_chi > 0
                K_DCHI_ = K_DCHI_SB_;
            elseif d_chi < 0
                K_DCHI_ = K_DCHI_P_;
            else
                K_DCHI_ = 0;
            end
            F = K_P_ * (1 - U_m) + K_CHI_ * chi_m^2 + K_DP_ * abs(U_m_last - U_m) + K_DCHI_ * d_chi^2;
        end
        function [C_N, R_N, cost_N] = calc_cost_collision(self, os_traj, ts_traj, dt, N)
            D_SAFE_ = repmat(self.gap_buffer * self.tuning_param.D_SAFE_, N, 1);
            if size(ts_traj, 2) > 4
                D_SAFE_ = D_SAFE_ + ts_traj(1:N, 5);
            end
            P_ = self.tuning_param.P_;
            Q_ = self.tuning_param.Q_;
            K_COLL_ = self.tuning_param.K_COLL_;

            gap = sbmpc.hullGap(os_traj(1:N, 1:3), ts_traj(1:N, 1:3), self.hull_half);

            obs_U = ts_traj(1:N, 4);
            obs_psi = ts_traj(1:N, 3);
            os_U = os_traj(1:N, 4);
            os_psi = os_traj(1:N, 3);

            vrel_x = os_U .* cos(os_psi) - obs_U .* cos(obs_psi);
            vrel_y = os_U .* sin(os_psi) - obs_U .* sin(obs_psi);

            t = (1:N).' * dt;
            mask = gap < D_SAFE_;

            R_N = zeros(N, 1);
            C_N = zeros(N, 1);
            R_N(mask) = (1 ./ (abs(t(mask)) .^ P_)) .* ((D_SAFE_(mask) ./ max(gap(mask), 0.5)) .^ Q_);
            C_N(mask) = K_COLL_ * (vrel_x(mask).^2 + vrel_y(mask).^2);

            C_N = C_N.';
            R_N = R_N.';
            cost_N = C_N .* R_N;
        end
        function [CL_N, OT_N, SB_N, HO_N, CR_N, mu_N, cost_N] = calc_cost_COLREGS(self, os_traj, ts_traj, N)
            D_CLOSE_ = self.tuning_param.D_CLOSE_;
            PHI_OT_ = self.tuning_param.PHI_OT_;
            PHI_HO_ = self.tuning_param.PHI_HO_;
            PHI_AH_ = self.tuning_param.PHI_AH_;
            PHI_CR_ = self.tuning_param.PHI_CR_;
            KAPPA_ = self.tuning_param.KAPPA_;

            dx = ts_traj(1:N, 1) - os_traj(1:N, 1);
            dy = ts_traj(1:N, 2) - os_traj(1:N, 2);
            d_norm = sqrt(dx.^2 + dy.^2);

            obs_U = ts_traj(1:N, 4);
            obs_psi = ts_traj(1:N, 3);
            os_U = os_traj(1:N, 4);
            os_psi = os_traj(1:N, 3);

            os_u = os_U .* cos(os_psi);
            os_v = os_U .* sin(os_psi);
            obs_u = obs_U .* cos(obs_psi);
            obs_v = obs_U .* sin(obs_psi);

            v_s_norm = abs(os_U);
            v_o_norm = abs(obs_U);
            dot_so = os_u .* obs_u + os_v .* obs_v;

            CL = d_norm <= D_CLOSE_;
            OT = (dot_so > cos(PHI_OT_) .* v_s_norm .* v_o_norm) & (v_s_norm < v_o_norm);

            phi = mod((atan2(dy, dx) - os_psi) + pi, 2*pi) - pi;
            SB = phi <= 0;

            safe_d = max(d_norm, eps);
            los_x = dx ./ safe_d;
            los_y = dy ./ safe_d;
            dot_s_los = os_u .* los_x + os_v .* los_y;
            HO = (v_o_norm > 0.05) ...
               & (dot_so < -cos(PHI_HO_) .* v_s_norm .* v_o_norm) ...
               & (dot_s_los > cos(PHI_AH_) .* v_s_norm);

            CR = dot_so < cos(PHI_CR_) .* v_s_norm .* v_o_norm;

            mu = (CL & SB & HO) | (CL & SB & CR & ~OT);

            CL_N = CL.';
            OT_N = OT.';
            SB_N = SB.';
            HO_N = HO.';
            CR_N = CR.';
            mu_N = mu.';
            cost_N = KAPPA_ * double(mu_N);
        end
    end
end

