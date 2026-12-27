classdef LOSguidance < guidance
    % Class Name: guidance
    %
    % Description:
    %   This is a subclass created to contain methods related to
    %   Line-of-Sight Guidance Law.
    %
    % Author:
	% 	Dhanika Mahipala
    %   Hoang Anh Tran
    % 

    properties (Constant, Hidden)
        default_K_p = 1.0 / 200.0;
    end

    properties 
        K_p
        lead = 0 % start turning this far before a bend [m]
    end
    
    methods
        function losgObj = LOSguidance(varargin)
            % Creates an instance of the LOS guidance class.
            % losg = LOSguidance(Kp, Ra, pass_angle_threshold)
            %
            % INPUTS:
            %       Kp -> Proportional gain in LOS law, K_p = 1 / lookahead 
            %             distance.
            %             scalar | double
            %       Ra, pass_angle_threshold ->
            %             For more information about these parameters 
            %             type: 'help guidance' in the command window.
            
            p = inputParser;
            p.KeepUnmatched = true;
            addParameter(p, 'K_p', LOSguidance.default_K_p, @(x) validateattributes(x, {'double'}, {'scalar'}));
            addParameter(p, 'R_a', guidance.default_R_a);
            addParameter(p, 'pass_angle_threshold', guidance.default_pass_angle_threshold);
            parse(p, varargin{:});
           
            losgObj = losgObj@guidance('R_a', p.Results.R_a, 'pass_angle_threshold', p.Results.pass_angle_threshold);
            losgObj.K_p = p.Results.K_p;
        end
        function [chi_d, U_d] = compute_LOSRef(self, wp_pos, wp_speed, x, wp_idx, angle_out, chi_d_prev,i)
            % Compute reference course angles and speeds using the LOS guidance
            % law with saturation on chi_d to limit rapid changes.
            % [chi_d, U_d] = compute_LOSRef(wp_pos, wp_speed, x, wp_idx, angle_out)
            %           
            % INPUTS:
            %       wp_pos -> list of position coordinates of the waypoints
            %                 wp_pos -> [x_1, y_1;
            %                            x_2, y_2;
            %                               ...
            %                            x_n, y_n]
            %                 size (: x 2)  | matrix | double
            %       wp_speed -> expected speed at each waypoint
            %                   wp_speed -> [u_1;
            %                                u_2;
            %                                ...
            %                                u_n]
            %                   size (: x 1) | vector | double
            %       x -> current state of the vessel [u, v, r, x, y, psi]
            %            size (1 x 6) | vector | double
            %       wp_idx -> current waypoint index. use the function
            %                 find_active_wp_segment() to find the current 
            %                 waypoint index.
            %                 scalar | double
            %       angle_out -> preference angle output: 1 <=> course angle;
            %                                             2 <=> heading angle.
            
            chi_rate_max = pi/45; % Maximum rate of course update = 2 degrees per time step
            wp_pos = wp_pos';
            wp_speed = wp_speed';
            
            x_los= [x(4), x(5), x(6), sqrt(x(1)^2+x(2)^2)]; % x_los = [x y psi U]
            x_los = x_los';

            n_wps = length(wp_speed);
            if wp_idx >= n_wps
                L_wp_segment = wp_pos(:, wp_idx) - wp_pos(:, wp_idx - 1);
            else
                L_wp_segment = wp_pos(:, wp_idx + 1) - wp_pos(:, wp_idx);
            end

            alpha = atan2(L_wp_segment(2), L_wp_segment(1));
            e = -(x_los(1) - wp_pos(1, wp_idx)) * sin(alpha) + (x_los(2) - wp_pos(2, wp_idx)) * cos(alpha);
            if angle_out == 1
                chi_r = atan2(-(self.K_p * e), 1);
            elseif angle_out == 2
                chi_r = atan2(-(self.K_p * e), 1) - asin(x(2)/x_los(4) + 1e-4);
            end
            if self.lead > 0 && wp_idx < n_wps
                % Use the course of the segment that lies lead metres ahead along the route.
                d = diff(wp_pos(:, wp_idx:end), 1, 2);
                along = [cos(alpha), sin(alpha)] * (x_los(1:2) - wp_pos(:, wp_idx));
                k = find([0, cumsum(vecnorm(d(:, 1:end-1), 2, 1))] <= max(along + self.lead, 0), 1, 'last');
                alpha = atan2(d(2, k), d(1, k));
            end
            chi_d_raw = utils.wrap_angle_to_pmpi(alpha + chi_r);

            chi_d_rate = utils.wrap_angle_diff_to_pmpi(chi_d_raw, chi_d_prev);
            if abs(chi_d_rate)> chi_rate_max
                chi_d_rate = sign(chi_d_rate)* chi_rate_max;
            end

            chi_d = utils.wrap_angle_to_pmpi(chi_d_prev + chi_d_rate);
            
            U_d = wp_speed(wp_idx);
        end
    end
end

