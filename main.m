function main()
clc
clear
close all
fprintf('%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%\n');
fprintf('AUTOBargeSim: MATLAB toolbox for the design and analysis of \nthe GNC System for autonomous inland vessels.\n');
fprintf('%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%\n');
	
% Prompt user to provide the directory for shape files
usePackageShapeFiles = input('Do you want to use the maps included in the package? (y/n): ', 's');
    
ship_gap = 5; % minimum hull-to-hull gap between ships (m)
if strcmpi(usePackageShapeFiles, 'y')
    % Prompt user to choose the area
    areaChoice = input(['Choose the area\n 1 for Albert canal,\n 2 for Gent area, or\n' ...
                        ' 3 for Port of Rotterdam: ']);
    switch areaChoice
        case 1
        shapeFileDirectory = fullfile(pwd, 'maps','demo','.shp', 'Albert canal');
        defaultStart = [4.4266966, 51.2383286];  % Default values for Albert canal
        defaultEnd = [4.5088209, 51.2361481];
        case 2
        shapeFileDirectory = fullfile(pwd, 'maps','demo','.shp', 'Gent area');
        defaultStart = [3.65876, 51.066];  % Default values for Gent area
        defaultEnd = [3.70328, 51.0254];
        case 3
        shapeFileDirectory = fullfile(pwd, 'maps','demo','.shp', 'Port of Rotterdam'); % Nieuwe Waterweg corridor
        defaultStart = [4.42795, 51.89630];
        defaultEnd = [4.45865, 51.89890];
        ship_gap = 20;
        otherwise
        error('Invalid choice. Please run the program again and select a valid area.');
    end
else
    shapeFileDirectory = input('Please provide the full directory path for the shape files: ', 's');
    defaultStart = [];  % No defaults for custom files
    defaultEnd = [];    
end
    
fprintf('Shape files directory set to: %s\n', shapeFileDirectory);

% Create a 'process' class object and plot the area
desirename=["depare","bridge","wtwaxs","lndare"];
warning('off','MATLAB:polyshape:repairedBySimplify');
simBbox = [];
if ~isempty(defaultStart) && ~isempty(defaultEnd)
    ptMin = min([defaultStart; defaultEnd], [], 1);
    ptMax = max([defaultStart; defaultEnd], [], 1);
    buf = max(max(ptMax - ptMin), 0.03);
    simBbox = [ptMin(1)-buf, ptMin(2)-buf; ptMax(1)+buf, ptMax(2)+buf];
end
pgon_memory = maps.load_region(desirename, shapeFileDirectory, simBbox);
maps.plot_region(pgon_memory);

%% Initialisation
t_f = 1e5; % final simulation time (sec)
h = 0.2; % sample time (sec)
colav_dt = 0.5; % SBMPC prediction sample time (sec); coarser than h to speed up COLAV

%% Vessel 1
vessel1 = [];

% Prompt user to provide start and end points
fprintf('Please select the start and end points for the route \n of the ownship from the map \n');
st=drawpoint;
en=drawpoint;
start_long = st.Position(1);
start_lat= st.Position(2);
end_long = en.Position(1);
end_lat = en.Position(2);

% Use defaults if user input is empty
if isempty(start_lat) || isempty(start_long) || isempty(end_lat) || isempty(end_long)
    startPoint = defaultStart;
    endPoint = defaultEnd;
else
    startPoint = [start_long, start_lat];
    endPoint = [end_long, end_lat];
end

% Create planner and plan the path
plan = maps.planner(pgon_memory);
plan = plan.plan_path([startPoint(1), startPoint(2)], [endPoint(1), endPoint(2)]);
plan.plot_path(2);

%
wp_wgs84 = plan.path_points;
wp_depths = plan.path_depths;
if isnan(wp_wgs84(end,1))
    wp_wgs84 =wp_wgs84(1:end-1,:);
    wp_depths = wp_depths(1:end-1);
end
wgs84 = wgs84Ellipsoid;
lon0 = wp_wgs84(1,1);
lat0 = wp_wgs84(1,2);
wp_pos = zeros(length(wp_wgs84),2);
height = 0;
for i =1:length(wp_wgs84)
    [xEast,yNorth,~] = geodetic2enu(wp_wgs84(i,2),wp_wgs84(i,1),height,lat0,lon0,height,wgs84);
    wp_pos(i,:) = [xEast,yNorth];
end

% Create and initialise guidance class object
vessel1.guidance = LOSguidance();
vessel1.wp.pos = wp_pos;
vessel1.wp.depths = wp_depths;
vessel1.wp.speed = 100*ones(length(wp_pos),1);
vessel1.wp.idx = 1;
initial_state = [0 0 0 0 0 0]'; % Initial state [u v r x y psi] in column
vessel1.chi_d_prev = initialHeading(wp_pos);
[chi, ~] = vessel1.guidance.compute_LOSRef(vessel1.wp.pos, vessel1.wp.speed, initial_state', vessel1.wp.idx, 1, vessel1.chi_d_prev, 0);
initial_state = [0 0 0 wp_pos(1, 1) wp_pos(1, 2) chi]'; % Initial state [u v r x y psi] in column
vessel1.chi_d_prev = chi;
% Create and initialise model class objects
ship_dim = struct("scale", 1, "disp", 505, "L", 38.5, "L_R", 3.85, "B", 5.05, "d", 2.8, "C_b", 0.94, "C_p", 0.94, "S", 386.2, "u_0", 4.1, "x_G", 0);
env_set = struct("rho_water", 1000, "H", 5, "V_c", 0.1, "beta_c", 0);
prop_params = struct("D_P", 1.2, "x_P_dash", -0.5, "t_P", 0.249, "w_P0", 0.493, "k_0", 0.6, "k_1", -0.3, "k_2", -0.5, "n_dot", 50);
rud_params = struct("C_R", 3.2, "B_R", 2.8, "l_R_dash", -0.71, "t_R", 0.387, "alpha_H", 0.312, "gamma_R", 0.395, "epsilon", 1.09, "kappa", 0.5, "x_R_dash", -0.5, "x_H_dash", -0.464, "delta_dot", 5);
vessel1.model = modelClass(ship_dim);
vessel1.model = vessel1.model.ship_params_calculator(env_set, rud_params);
vessel1.model = vessel1.model.set_depth_profile(vessel1.wp.pos, vessel1.wp.depths, env_set.H);
vessel1.model.sensor_state = initial_state;

% Create and initialise actuator class objects
vessel1.actuators = actuatorClass(ship_dim, prop_params, rud_params);
L = vessel1.model.ship_dim.L;
K_dash = vessel1.model.KTindex.K_dash;
T_dash = vessel1.model.KTindex.T_dash;
% Create and initialise control class object
pid_params = struct("K_p",120,"T_i",20,"T_d",10,"psi_d_old",0,"error_old",0);
mpc_params = struct('Ts', 0.2, 'N', 80, 'headingGain', 100, 'rudderGain', 0.005, 'max_iter', 100, 'deltaMAX', 34, 'K_dash', K_dash, 'T_dash', T_dash, 'L', L, 'w_r', 1e4); % w_r: yaw-rate damping (heading-form cost)
Flag_cont = input('Select the controller (Type 1 for PID or 2 for MPC): '); 

vessel1.control.output = [200; 0]; % Initial control
vessel1.control.param = [];
vessel1.err.xtetot = 0;
vessel1.err.psi_er_tot = 0;
if Flag_cont == 2
    vessel1.control.model=controlClass(Flag_cont,mpc_params);
    vessel1.control.param.mpc_nlp = vessel1.control.model.init_mpc();
    vessel1.control.param.args = vessel1.control.model.constraintcreator();
    vessel1.control.param.next_guess = vessel1.control.model.initial_guess_creator(vertcat(vessel1.model.sensor_state(3), vessel1.model.sensor_state(6)), vessel1.control.output);
elseif Flag_cont == 1
    vessel1.control.model = controlClass(Flag_cont,pid_params);
else
    error('Invalid Input. Please run main.m again');
end

add_ts_vessel = input('Do you want to add a target vessel? (y/n): ', 's');
if strcmpi(add_ts_vessel, 'y')
    share_routes = input('Do the ships share their planned routes? (y/n, n = each ship predicts the other''s route): ', 's');
    fairway = pgon_memory(strcmp({pgon_memory.name}, 'wtwaxs')).lines;
    % Initialize colision avoidance
    vessel1.colav.alg = sbmpc(45, colav_dt, 'U_ca_', 1, 'D_SAFE_', ship_gap); % course-only at fixed rpm
    vessel1.colav.alg = vessel1.colav.alg.set_depare_polyshape(plan.depare_polyshape, lat0, lon0);
    vessel1.colav.alg = vessel1.colav.alg.set_fairway(fairway, lat0, lon0);
    vessel1.wp.pos = vessel1.colav.alg.starboard_route(vessel1.wp.pos);
    vessel1.guidance.lead = 45; vessel1.guidance.K_p = 1/100; % turn early and hold the shifted route closely
    vessel1.colav.param = [1; 0]; % chi_m, U_m
end

%% Vessel 2
vessel2 = [];

% Prompt user to provide start and end points
if strcmpi(add_ts_vessel, 'y')
    fprintf('Please select the start and end points for the route \n of the targetship from the map \n');
    st=drawpoint;
    en=drawpoint;
    start_long = st.Position(1);
    start_lat= st.Position(2);
    end_long = en.Position(1);
    end_lat = en.Position(2);
    
    % Use defaults if user input is empty
    if isempty(start_lat) || isempty(start_long) || isempty(end_lat) || isempty(end_long)
        startPoint = defaultStart;
        endPoint = defaultEnd;
    else
        startPoint = [start_long, start_lat];
        endPoint = [end_long, end_lat];
    end
   
    % Reuse the pre-built planner graph for the target vessel
    plan2 = maps.planner(pgon_memory);
    plan2 = plan2.plan_path([startPoint(1), startPoint(2)], [endPoint(1), endPoint(2)]);
    plan2.plot_path(2);
    
    %
    wp_wgs84 = plan2.path_points;
    wp_depths = plan2.path_depths;
    if isnan(wp_wgs84(end,1))
        wp_wgs84 = wp_wgs84(1:end-1,:);
        wp_depths = wp_depths(1:end-1);
    end
    wgs84 = wgs84Ellipsoid;
    wp_pos = zeros(length(wp_wgs84),2);
    height = 0;
    for i =1:length(wp_wgs84)
        [xEast,yNorth,~] = geodetic2enu(wp_wgs84(i,2),wp_wgs84(i,1),height,lat0,lon0,height,wgs84);
        wp_pos(i,:) = [xEast,yNorth];
    end

    % Create and initialise guidance class object
    vessel2.guidance = LOSguidance();
    vessel2.wp.pos = wp_pos;
    vessel2.wp.depths = wp_depths;
    vessel2.wp.speed = 100*ones(length(wp_pos),1);
    vessel2.wp.idx = 1;
    vessel2.chi_d_prev = initialHeading(wp_pos);
    [chi, ~] = vessel2.guidance.compute_LOSRef(vessel2.wp.pos, vessel2.wp.speed, [0 0 0 0 0 0], vessel2.wp.idx, 1, vessel2.chi_d_prev, 0);
    initial_state = [0 0 0 wp_pos(1, 1) wp_pos(1, 2) chi]'; % Initial state [u v r x y psi] in column
    vessel2.chi_d_prev = chi;
    % Create and initialise model class objects
    ship_dim = struct("scale", 1, "disp", 505, "L", 38.5, "L_R", 3.85, "B", 5.05, "d", 2.8, "C_b", 0.94, "C_p", 0.94, "S", 386.2, "u_0", 4.1, "x_G", 0);
    env_set = struct("rho_water", 1000, "H", 5, "V_c", 0.1, "beta_c", 0);
    prop_params = struct("D_P", 1.2, "x_P_dash", -0.5, "t_P", 0.249, "w_P0", 0.493, "k_0", 0.6, "k_1", -0.3, "k_2", -0.5, "n_dot", 50);
    rud_params = struct("C_R", 3.2, "B_R", 2.8, "l_R_dash", -0.71, "t_R", 0.387, "alpha_H", 0.312, "gamma_R", 0.395, "epsilon", 1.09, "kappa", 0.5, "x_R_dash", -0.5, "x_H_dash", -0.464, "delta_dot", 5);
    vessel2.model = modelClass(ship_dim);
    vessel2.model = vessel2.model.ship_params_calculator(env_set, rud_params);
    vessel2.model = vessel2.model.set_depth_profile(vessel2.wp.pos, vessel2.wp.depths, env_set.H);
    vessel2.model.sensor_state = initial_state;
 
    % Create and initialise actuator class objects
    vessel2.actuators = actuatorClass(ship_dim, prop_params, rud_params);
    L = vessel2.model.ship_dim.L;
    K_dash = vessel2.model.KTindex.K_dash;
    T_dash = vessel2.model.KTindex.T_dash;
    % Create and initialise control class object
    pid_params = struct("K_p",120,"T_i",20,"T_d",10,"psi_d_old",0,"error_old",0);
    mpc_params = struct('Ts', 0.2, 'N', 80, 'headingGain', 100, 'rudderGain', 0.005, 'max_iter', 200, 'deltaMAX', 34, 'K_dash', K_dash, 'T_dash', T_dash, 'L', L, 'w_r', 1e4); % w_r: yaw-rate damping (heading-form cost)
    vessel2.control.output = [200; 0]; % Initial control
    vessel2.control.param = [];
    vessel2.err.xtetot = 0;
    vessel2.err.psi_er_tot = 0;
    if Flag_cont == 2
        vessel2.control.model=controlClass(Flag_cont,mpc_params);
        vessel2.control.param.mpc_nlp = vessel2.control.model.init_mpc();
        vessel2.control.param.args = vessel2.control.model.constraintcreator();
        vessel2.control.param.next_guess = vessel2.control.model.initial_guess_creator(vertcat(vessel2.model.sensor_state(3), vessel2.model.sensor_state(6)), vessel2.control.output);
    else
        vessel2.control.model = controlClass(Flag_cont,pid_params);
    end

    % Initialize collision avoidance
    vessel2.colav.alg = sbmpc(45, colav_dt, 'U_ca_', 1, 'D_SAFE_', ship_gap); % course-only at fixed rpm
    vessel2.colav.alg = vessel2.colav.alg.set_depare_polyshape(plan2.depare_polyshape, lat0, lon0);
    vessel2.colav.alg = vessel2.colav.alg.set_fairway(fairway, lat0, lon0);
    vessel2.wp.pos = vessel2.colav.alg.starboard_route(vessel2.wp.pos);
    vessel2.guidance.lead = 45; vessel2.guidance.K_p = 1/100; % turn early and hold the shifted route closely
    if ~strcmpi(share_routes, 'n')
        vessel1.colav.alg.ts_routes = {vessel2.wp.pos};
        vessel2.colav.alg.ts_routes = {vessel1.wp.pos};
    end
    vessel2.colav.param = [1; 0]; % chi_m, U_m
end

vessels = [vessel1; vessel2];

STOP = zeros(numel(vessels),1);
stop_time =zeros(numel(vessels),1);


n_xout_cols = 12; % [time u v r x y psi n delta u_dot v_dot r_dot]
n_pout_cols = 4;  % [xte psi_er xtetot psi_er_tot]
xout = zeros(numel(vessels), t_f, n_xout_cols);
pout = zeros(numel(vessels), t_f, n_pout_cols);

has_ts = strcmpi(add_ts_vessel, 'y');

%% Start the loop for simulation
for i = 1:t_f
    if i==1
       fprintf('The simulation has started... \n Please wait. This may take a while.')
    end
    n_v = numel(vessels);
    ts_states_all = zeros(n_v, 6);
    for v = 1:n_v
        ts_states_all(v, :) = vessels(v).model.sensor_state;
    end

    vessels_hold = vessels;
    time = (i - 1) * h;
    if i > 1
        pout_carry = squeeze(pout(:, i-1, :));
        if isvector(pout_carry); pout_carry = pout_carry.'; end
    else
        pout_carry = zeros(n_v, 4);
    end

    for j = 1:n_v
        if STOP(j) == 0
            ts_sensor_states = ts_states_all(setxor(1:n_v, j), :);
            [vessels_hold(j), xout_row, pout_row, stop_now] = stepVessel(vessels_hold(j), ts_sensor_states, i, h, Flag_cont, has_ts, env_set, time);
            xout(j, i, :) = xout_row;
            pout(j, i, :) = pout_row;
            if stop_now
                STOP(j) = 1;
                stop_time(j) = i;
            end
        else
            os_j = vessels_hold(j);
            os_j.model.sensor_state = [0;0;0;os_j.model.sensor_state(4);os_j.model.sensor_state(5);os_j.model.sensor_state(6)];
            os_j.model.sensor_state_dot = [0;0;0;0;0;0];
            os_j.control.output = [0;0];
            xout(j, i, :) = [time, os_j.model.sensor_state', os_j.actuators.ctrl_actual, os_j.model.sensor_state_dot(1:3)'];
            pout(j, i, :) = pout_carry(j, :);
            vessels_hold(j) = os_j;
        end
    end

    if prod(STOP)==1
        break;
    end
    vessels = vessels_hold;
end

xout = xout(:, 1:i, :);
pout = pout(:, 1:i, :);

% time-series
t = xout(1, :, 1);
u = xout(1, :, 2);
v = xout(1, :, 3);
r = xout(1, :, 4) * 180 / pi;
x = xout(1, :, 5);
y = xout(1, :, 6);
psi_rad = xout(1, :, 7);
psi = xout(1, :, 7) * 180 / pi;
n = xout(1, :, 8);
delta = xout(1, :, 9);
u_dot = xout(1, :, 10);
v_dot = xout(1, :, 11);
r_dot = xout(1, :, 12) * 180 / pi;

xte = pout(1, :, 1);
psi_er = pout(1, :, 2) * 180 / pi;
xtetot = pout(1, :, 3);
psi_er_tot = pout(1, :, 4) * 180 / pi;

if strcmpi(add_ts_vessel, 'y')
    x_ts = xout(2, :, 5);
    y_ts = xout(2, :, 6);
    psi_ts_rad = xout(2, :, 7);
    psi_ts = xout(2, :, 7) * 180 / pi;
end

[nominal_time_os, nominal_dist_os, actual_time_os, actual_dist_os] = vessels(1).guidance.perf(vessels(1).wp.pos,x,y,3,h,stop_time(1),3);
if strcmpi(add_ts_vessel, 'y')
[nominal_time_ts, nominal_dist_ts, actual_time_ts, actual_dist_ts] = vessels(2).guidance.perf(vessels(2).wp.pos,x_ts,y_ts,3,h,stop_time(2),3);
end
% Convert ENU to WGS84
ship_wgs84 =zeros(length(x),2);
for i =1:length(x)
    [lat,lon,~] = enu2geodetic(x(i),y(i),0,lat0,lon0,height,wgs84Ellipsoid);
    ship_wgs84(i,:) = [lat,lon];
end

if strcmpi(add_ts_vessel, 'y')
    tship_wgs84 =zeros(length(x_ts),2);
    for i =1:length(x_ts)
        [lat2,lon2,~] = enu2geodetic(x_ts(i),y_ts(i),0,lat0,lon0,height,wgs84Ellipsoid);
        tship_wgs84(i,:) = [lat2,lon2];
    end
end
%% Plots
figure(1)
hold on
lat=ship_wgs84(:,1);
lon=ship_wgs84(:,2);
plot(lon,lat,'-b',LineWidth=1.5)

if strcmpi(add_ts_vessel, 'y')
    lat2=tship_wgs84(:,1);
    lon2=tship_wgs84(:,2);
    plot(lon2,lat2,'-g',LineWidth=1.5)
end
% Stop button: stops the loop and closes the window
uicontrol('Style', 'pushbutton', 'String', 'Stop', ...
              'Position', [20 20 60 20], ...
              'Callback', @(src, event) stopAndClose(figure(1)));
set(figure(1), 'UserData', true);

%Draw ship
L=38.5;%ship_length
B=5.05;%ship_width
tr=2;
ship_body = [-L/2, -B/2; L/2, -B/2; L/2, B/2; -L/2, B/2];
ship_nose = [L/2, -B/2;L/2 + tr, 0; L/2, B/2];

%Animate ship motion
lat_ref = lat(1); % Reference latitude
meters_per_deg_lat = 111320;
meters_per_deg_lon = 111320 * cos(deg2rad(lat_ref));

%Function to transform the ship vertices
%transform_vertices = @(vertices, angle, x, y) (vertices * [cosd(angle), sind(angle); -sind(angle), cosd(angle)]) + [x, y];
transform_vertices_geo = @(vertices, angle, lat, lon) ...
    (vertices * [cos(angle), sin(angle); -sin(angle), cos(angle)] * diag([1/meters_per_deg_lon, 1/meters_per_deg_lat])) + [lon, lat];

% Initial transformation and plotting
transformed_body_os = transform_vertices_geo(ship_body, psi_rad(1), lat(1), lon(1));
transformed_nose_os = transform_vertices_geo(ship_nose, psi_rad(1), lat(1), lon(1));

if strcmpi(add_ts_vessel, 'y')
    transformed_body_ts = transform_vertices_geo(ship_body, psi_ts_rad(1), lat2(1), lon2(1));
    transformed_nose_ts = transform_vertices_geo(ship_nose, psi_ts_rad(1), lat2(1), lon2(1));
end

ship_body_plot_os = fill(transformed_body_os(:,1), transformed_body_os(:,2), 'g');
ship_nose_plot_os = fill(transformed_nose_os(:,1), transformed_nose_os(:,2), 'y');

if strcmpi(add_ts_vessel, 'y')
    ship_body_plot_ts = fill(transformed_body_ts(:,1), transformed_body_ts(:,2), 'g');
    ship_nose_plot_ts = fill(transformed_nose_ts(:,1), transformed_nose_ts(:,2), 'y');
end

for k=2:length(x)-1
    % If the figure has been closed manually
    if ~ishandle(figure(1))
        break;
    end
    transformed_body_os = transform_vertices_geo(ship_body, psi_rad(k), lat(k), lon(k));
    transformed_nose_os = transform_vertices_geo(ship_nose, psi_rad(k), lat(k), lon(k));
    
      if strcmpi(add_ts_vessel, 'y')
        transformed_body_ts = transform_vertices_geo(ship_body, psi_ts_rad(k), lat2(k), lon2(k));
        transformed_nose_ts = transform_vertices_geo(ship_nose, psi_ts_rad(k), lat2(k), lon2(k));
      end

    % Update the ship's position
    set(ship_body_plot_os, 'XData', transformed_body_os(:,1), 'YData', transformed_body_os(:,2));
    set(ship_nose_plot_os, 'XData', transformed_nose_os(:,1), 'YData', transformed_nose_os(:,2));
    if strcmpi(add_ts_vessel, 'y')
        set(ship_body_plot_ts, 'XData', transformed_body_ts(:,1), 'YData', transformed_body_ts(:,2));
        set(ship_nose_plot_ts, 'XData', transformed_nose_ts(:,1), 'YData', transformed_nose_ts(:,2));
    end
    pause(0.01);
    
    % If the Stop button is pressed
    if ~get(figure(1), 'UserData')
        break;  
    end
end

f2=figure(2);
movegui(f2,'northwest');
plot(vessel1.wp.pos(:,1),vessel1.wp.pos(:,2),'-*r',LineWidth=1.5)
hold on
plot(x, y, '-b',LineWidth=1.5)
grid, axis('equal'), xlabel('East (x)'), ylabel('North (y)'), title('Ship position')

if strcmpi(add_ts_vessel, 'y')
    plot(vessel2.wp.pos(:,1),vessel2.wp.pos(:,2),'-*m',LineWidth=1.5)
    plot(x_ts, y_ts, '-g',LineWidth=1.5)
    legend('Own ships Desired Path with Waypoints', 'Own ships Actual Path',...
        'Target ships Desired Path with Waypoints', 'Target ships Actual Path');
else
legend('Desired Path with waypoints', 'Actual Path');
end

f3=figure(3);
movegui(f3,'northeast');
subplot(321),plot(t,u,'r'),xlabel('time (s)'),title('u (m/s)'),grid
hold on;
subplot(322),plot(t,v,'r'),xlabel('time (s)'),title('v (m/s)'),grid
subplot(323),plot(t,r,'r'),xlabel('time (s)'),title('yaw rate r (deg/s)'),grid
subplot(324),plot(t,psi,'r'),xlabel('time (s)'),title('yaw angle \psi (deg)'),grid
subplot(325),plot(t,delta,'r'),xlabel('time (s)'),title('rudder angle \delta (deg)'),grid 
subplot(326),plot(t,n,'r'),xlabel('time (s)'),title('rpm'),grid

f4=figure(4);
movegui(f4,'southeast');
subplot(211),plot(t,xte),xlabel('time (s)'),title('Cross-track error (m)'),grid
subplot(212),plot(t,psi_er),xlabel('time (s)'),title('Heading error (deg)'),grid

fprintf('Own Ship Nominal time:%d \n',nominal_time_os);
fprintf('Own Ship Nominal distance:%d \n',nominal_dist_os);
fprintf('Own Ship Actual time:%d \n',actual_time_os);
fprintf('Own Ship Actual distance:%d \n',actual_dist_os);

if strcmpi(add_ts_vessel, 'y')
fprintf('Target Ship Nominal time:%d \n',nominal_time_ts);
fprintf('Target Ship Nominal distance:%d \n',nominal_dist_ts);
fprintf('Target Ship Actual time:%d \n',actual_time_ts);
fprintf('Target Ship Actual distance:%d \n',actual_dist_ts);
end

fprintf('Total accumulated cross-track error:%d \n',xtetot(end));
fprintf('Total accumulated heading error:%d \n',psi_er_tot(end));
end

function stopAndClose(figHandle)
        set(figHandle, 'UserData', false);
        %close(figHandle);
end
