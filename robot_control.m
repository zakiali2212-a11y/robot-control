function robot_control
% ROBOT_CONTROL  Keyboard control of a planar two-joint robot.
% Run by typing robot_control in the MATLAB Command Window.
L1 = 0.30;                     % First link length [m]
L2 = 0.20;                     % Second link length [m]
home = deg2rad([30 60]);
q = home;
jointMode = true;

fig = uifigure('Name','Two-Joint Robot Control','Position',[100 100 650 680], ...
    'WindowKeyPressFcn',@keyPressed);
layout = uigridlayout(fig,[5 1]);
layout.RowHeight = {32,'1x',28,28,28};
controls = uigridlayout(layout,[1 3]);
controls.ColumnWidth = {'1x','1x','1x'};
controls.Padding = [0 0 0 0];
uibutton(controls,'Text','Joint Mode (J)','ButtonPushedFcn',@(~,~)selectMode(true));
uibutton(controls,'Text','Cartesian Mode (C)','ButtonPushedFcn',@(~,~)selectMode(false));
uibutton(controls,'Text','Reset (R)','ButtonPushedFcn',@(~,~)resetPose());

ax = uiaxes(layout);
hold(ax,'on');
grid(ax,'on');
axis(ax,'equal');
xlim(ax,[-0.56 0.56]);
ylim(ax,[-0.56 0.56]);
xlabel(ax,'x [m]');
ylabel(ax,'y [m]');
t = linspace(0,2*pi,361);
for radius = [abs(L1-L2), L1+L2]
    plot(ax,radius*cos(t),radius*sin(t),'--','Color',[.62 .68 .73]);
end
link1 = plot(ax,nan,nan,'o-','LineWidth',4,'Color',[.12 .34 .55]);
link2 = plot(ax,nan,nan,'o-','LineWidth',4,'Color',[0 .49 .42]);
tcpLabel = text(ax,0,0,'  TCP','FontWeight','bold');
numbers = uilabel(layout,'HorizontalAlignment','center');
hint = uilabel(layout,'HorizontalAlignment','center');
status = uilabel(layout,'HorizontalAlignment','center');
updatePose();

    function keyPressed(~,event)
        switch event.Key
            case 'j', selectMode(true);
            case 'c', selectMode(false);
            case 'r', resetPose();
            case 'rightarrow', move([1 0]);
            case 'leftarrow',  move([-1 0]);
            case 'uparrow',    move([0 1]);
            case 'downarrow',  move([0 -1]);
        end
    end

    function selectMode(useJointMode)
        jointMode = useJointMode;
        updatePose();
    end

    function resetPose()
        q = home;
        updatePose();
    end

    function move(direction)
        if jointMode
            q = q + deg2rad(5)*direction;
        else
            [~,tcp] = forward(q);
            target = tcp + 0.01*direction;
            solutions = inverse(target);
            if isempty(solutions)
                status.Text = 'Target is outside the workspace. Position held.';
                return
            end
            % Choose the least joint movement, allowing for equivalent angles.
            delta = solutions - q;
            delta = atan2(sin(delta),cos(delta));
            [~,nearest] = min(sum(delta.^2,2));
            q = q + delta(nearest,:);
        end
        updatePose();
    end

    function [elbow,tcp,heading] = forward(angles)
        heading = sum(angles);
        elbow = L1*[cos(angles(1)),sin(angles(1))];
        tcp = elbow + L2*[cos(heading),sin(heading)];
    end

    function solutions = inverse(target)
        x = target(1);
        y = target(2);
        c2 = (x^2 + y^2 - L1^2 - L2^2)/(2*L1*L2);
        if abs(c2) > 1 + 1e-12
            solutions = [];
            return
        end
        % Clamp tiny floating-point errors at the workspace boundary.
        elbowAngle = acos(max(-1,min(1,c2)));
        q2 = [elbowAngle; -elbowAngle];
        q1 = atan2(y,x) - atan2(L2*sin(q2), L1+L2*cos(q2));
        solutions = [q1 q2];
    end

    function updatePose()
        [elbow,tcp,heading] = forward(q);
        set(link1,'XData',[0 elbow(1)],'YData',[0 elbow(2)]);
        set(link2,'XData',[elbow(1) tcp(1)],'YData',[elbow(2) tcp(2)]);
        tcpLabel.Position = [tcp 0];
        heading = atan2(sin(heading),cos(heading));
        numbers.Text = sprintf( ...
            'q1 = %.1f deg    q2 = %.1f deg    x = %.4f m    y = %.4f m    heading = %.1f deg', ...
            rad2deg(q(1)),rad2deg(q(2)),tcp(1),tcp(2),rad2deg(heading));
        if jointMode
            title(ax,'Joint Mode');
            hint.Text = 'Left / Right: q1    Down / Up: q2    Step: 5 deg';
        else
            title(ax,'Cartesian Mode');
            hint.Text = 'Left / Right: x    Down / Up: y    Step: 0.01 m';
        end
        status.Text = '';
    end
end
