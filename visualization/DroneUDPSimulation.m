function DroneUDPSimulation
    port = 4320;
    try 
        clear u; 
    catch
    end
disp('Waiting for UDP data...');
try
    u = udpport("datagram", "IPV4", "LocalHost", "0.0.0.0", "LocalPort", port);
catch e
    error('Failed to create UDP port. Make sure no other programn is using port 4210.');
end
f = figure('Name', 'Drone UDP Telemetry', 'Color', [0.1 0.1 0.1], ...
        'NumberTitle', 'off', 'Position', [100 100 800 600]);
ax = axes('Parent', f, 'Color', [0.2 0.2 0.2], ...
        'XColor', 'w', 'YColor', 'w', 'ZColor', 'w', ...
        'XLim', [-2 2], 'YLim', [-2 2], 'ZLim', [-2 2]);
hold(ax, 'on');
grid(ax, 'on');
axis(ax, 'equal');
xlabel(ax, 'X (Roll Axis)'); ylabel(ax, 'Y (Pitch Axis)'); zlabel(ax, 'Z (Yaw Axis)');
view(ax, -30, 20); 
droneGroup = hgtransform('Parent', ax);
[cx, cy, cz] = sphere(10);
surface(0.3*cx, 0.3*cy, 0.1*cz, 'FaceColor', 'r', 'EdgeColor', 'none', 'Parent', droneGroup);
patch('XData', [-1.5 1.5 1.5 -1.5], 'YData', [-0.1 -0.1 0.1 0.1], 'ZData', [0 0 0 0], ...
    'FaceColor', 'c', 'EdgeColor', 'k', 'Parent', droneGroup);
patch('XData', [-0.1 -0.1 0.1 0.1], 'YData', [-1.5 1.5 1.5 -1.5], 'ZData', [0 0 0 0], ...
    'FaceColor', 'c', 'EdgeColor', 'k', 'Parent', droneGroup);
createProp(droneGroup, -1.5, 0);
createProp(droneGroup, 1.5, 0);
createProp(droneGroup, 0, -1.5);
createProp(droneGroup, 0, 1.5);
uicontrol('Style', 'pushbutton', 'String', 'Stop Simulation', ...
    'Position', [20 20 100 30], 'Callback', @stopSim);
running = true;
while running && isvalid(f)
    if u.NumDatagramsAvailable > 0
        packet = read(u, 1); 
        rawStr = char(packet.Data);
        strData = string(rawStr);
        try
            strData = strip(strData);
            vals = str2double(split(strData, ','));
            if length(vals) >= 2
                roll = vals(1);
                pitch = vals(2);
                rollRad = deg2rad(roll);
                pitchRad = deg2rad(pitch);
                M = makehgtform('xrotate', rollRad, 'yrotate', pitchRad);
                set(droneGroup, 'Matrix', M);
                title(ax, sprintf('Roll: %.2f | Pitch: %.2f', roll, pitch), 'Color', 'w'); 
                drawnow limitrate;
            end
        catch
        end
    else
        pause(0.001); 
    end
end

function stopSim(~, ~)
    running = false;
    clear u;
    close(f);
    disp('Simulation Stopped.');
end
function createProp(parent, x, y)
    t = linspace(0, 2*pi, 20);
    r = 0.4;
    px = r*cos(t) + x;
    py = r*sin(t) + y;
    pz = zeros(size(t));
    patch('XData', px, 'YData', py, 'ZData', pz, ...
        'FaceColor', [0.8 0.8 0.8], 'FaceAlpha', 0.5, 'Parent', parent);
end
end