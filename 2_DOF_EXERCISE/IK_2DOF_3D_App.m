classdef IK_2DOF_3D_App < matlab.apps.AppBase

    % Properties that correspond to app components
    properties (Access = public)
        UIFigure        matlab.ui.Figure
        UIAxes          matlab.ui.control.UIAxes

        XEditField      matlab.ui.control.NumericEditField
        YEditField      matlab.ui.control.NumericEditField
        ZEditField      matlab.ui.control.NumericEditField
        L1EditField     matlab.ui.control.NumericEditField
        L2EditField     matlab.ui.control.NumericEditField

        SolveIKButton   matlab.ui.control.Button
        HomeButton      matlab.ui.control.Button

        Theta1Label     matlab.ui.control.Label
        Theta2Label     matlab.ui.control.Label
        StatusLabel     matlab.ui.control.Label
    end

    properties (Access = private)
        theta1 double = 0
        theta2 double = 0
    end

    methods (Access = private)

        function startupPlot(app)
            grid(app.UIAxes, "on");
            axis(app.UIAxes, "equal");
            view(app.UIAxes, 3);
            xlabel(app.UIAxes, "X"); ylabel(app.UIAxes, "Y"); zlabel(app.UIAxes, "Z");
            app.UIAxes.XLim = [-0.5 0.5];
            app.UIAxes.YLim = [-0.5 0.5];
            app.UIAxes.ZLim = [-0.5 0.5];

            cla(app.UIAxes);
            app.drawRobot(app.theta1, app.theta2);
        end

        function [p0, p1, p2] = forwardKinematics(app, th1, th2, L1, L2)
            % Joint 1: yaw around Z
            % Joint 2: pitch around local Y after yaw
            % p0 = base, p1 = end of link1 offset, p2 = end effector

            p0 = [0;0;0];

            % After yaw, link1 offset goes in XY plane along rotated X axis
            p1 = [cos(th1)*L1; sin(th1)*L1; 0];

            % Link2 in yawed frame: [L2*cos(th2); 0; L2*sin(th2)] then yaw rotate
            v2_local = [L2*cos(th2); 0; L2*sin(th2)];
            Rz = [cos(th1) -sin(th1) 0;
                  sin(th1)  cos(th1) 0;
                  0         0        1];
            v2 = Rz * v2_local;

            p2 = p1 + v2;
        end

        function [th1, th2, ok, err] = inverseKinematics(app, x, y, z, L1, L2)
            % IK for:
            % x = cos(th1)*(L1 + L2*cos(th2))
            % y = sin(th1)*(L1 + L2*cos(th2))
            % z = L2*sin(th2)

            th1 = atan2(y, x);
            r = hypot(x, y);

            % Solve for th2 from:
            % r - L1 = L2*cos(th2),  z = L2*sin(th2)
            th2 = atan2(z, (r - L1));

            % Reachability check
            err = abs(((r - L1)^2 + z^2) - (L2^2));
            tol = 1e-4 + 1e-3*L2^2;   % practical tolerance
            ok = (err <= tol);
        end

        function drawRobot(app, th1, th2)
            L1 = app.L1EditField.Value;
            L2 = app.L2EditField.Value;

            [p0, p1, p2] = app.forwardKinematics(th1, th2, L1, L2);

            cla(app.UIAxes);

            % Robot links
            plot3(app.UIAxes, [p0(1) p1(1)], [p0(2) p1(2)], [p0(3) p1(3)], "-o", "LineWidth", 2);
            hold(app.UIAxes, "on");
            plot3(app.UIAxes, [p1(1) p2(1)], [p1(2) p2(2)], [p1(3) p2(3)], "-o", "LineWidth", 2);

            % Target point
            xt = app.XEditField.Value;
            yt = app.YEditField.Value;
            zt = app.ZEditField.Value;
            plot3(app.UIAxes, xt, yt, zt, "x", "LineWidth", 2, "MarkerSize", 10);

            % Nice axes limits based on link lengths
            R = L1 + L2;
            app.UIAxes.XLim = [-R R];
            app.UIAxes.YLim = [-R R];
            app.UIAxes.ZLim = [-R R];

            hold(app.UIAxes, "off");
        end

        function updateReadouts(app, th1, th2, ok, err)
            app.Theta1Label.Text = sprintf("θ1 (deg) = %.2f", rad2deg(th1));
            app.Theta2Label.Text = sprintf("θ2 (deg) = %.2f", rad2deg(th2));

            if ok
                app.StatusLabel.Text = "Status: Reachable";
            else
                app.StatusLabel.Text = sprintf("Status: Not reachable (err=%.4g)", err);
            end
        end

        % Button pushed function: SolveIKButton
        function SolveIKButtonPushed(app, ~)
            x = app.XEditField.Value;
            y = app.YEditField.Value;
            z = app.ZEditField.Value;
            L1 = app.L1EditField.Value;
            L2 = app.L2EditField.Value;

            [th1, th2, ok, err] = app.inverseKinematics(x, y, z, L1, L2);

            app.theta1 = th1;
            app.theta2 = th2;

            app.updateReadouts(th1, th2, ok, err);
            app.drawRobot(th1, th2);
        end

        % Button pushed function: HomeButton
        function HomeButtonPushed(app, ~)
            app.theta1 = 0;
            app.theta2 = 0;
            app.XEditField.Value = app.L1EditField.Value + app.L2EditField.Value;
            app.YEditField.Value = 0;
            app.ZEditField.Value = 0;

            [th1, th2, ok, err] = app.inverseKinematics(app.XEditField.Value, app.YEditField.Value, app.ZEditField.Value, ...
                                                        app.L1EditField.Value, app.L2EditField.Value);
            app.updateReadouts(th1, th2, ok, err);
            app.drawRobot(th1, th2);
        end
    end

    % App initialization and construction
    methods (Access = private)

        function createComponents(app)
            % Minimal programmatic UI (optional).
            % If you already created UI in Design View, you can delete this entire function.

            app.UIFigure = uifigure("Name", "2DOF 3D IK Simulator");
            app.UIFigure.Position = [100 100 900 550];

            app.UIAxes = uiaxes(app.UIFigure);
            app.UIAxes.Position = [320 50 560 470];

            % Fields
            app.XEditField = uieditfield(app.UIFigure, "numeric", "Position", [70 460 200 22], "Value", 0.25);
            uilabel(app.UIFigure, "Position", [20 460 40 22], "Text", "X");

            app.YEditField = uieditfield(app.UIFigure, "numeric", "Position", [70 420 200 22], "Value", 0);
            uilabel(app.UIFigure, "Position", [20 420 40 22], "Text", "Y");

            app.ZEditField = uieditfield(app.UIFigure, "numeric", "Position", [70 380 200 22], "Value", 0);
            uilabel(app.UIFigure, "Position", [20 380 40 22], "Text", "Z");

            app.L1EditField = uieditfield(app.UIFigure, "numeric", "Position", [70 320 200 22], "Value", 0.15);
            uilabel(app.UIFigure, "Position", [20 320 40 22], "Text", "L1");

            app.L2EditField = uieditfield(app.UIFigure, "numeric", "Position", [70 280 200 22], "Value", 0.20);
            uilabel(app.UIFigure, "Position", [20 280 40 22], "Text", "L2");

            app.SolveIKButton = uibutton(app.UIFigure, "push", "Text", "Solve IK", ...
                "Position", [70 230 200 30], "ButtonPushedFcn", @(~,e)SolveIKButtonPushed(app,e));

            app.HomeButton = uibutton(app.UIFigure, "push", "Text", "Home", ...
                "Position", [70 190 200 30], "ButtonPushedFcn", @(~,e)HomeButtonPushed(app,e));

            app.Theta1Label = uilabel(app.UIFigure, "Position", [20 140 280 22], "Text", "θ1 (deg) = 0");
            app.Theta2Label = uilabel(app.UIFigure, "Position", [20 110 280 22], "Text", "θ2 (deg) = 0");
            app.StatusLabel = uilabel(app.UIFigure, "Position", [20 80 280 22], "Text", "Status: -");
        end
    end

    methods (Access = public)

        function app = IK_2DOF_3D_App
            createComponents(app);
            startupPlot(app);
        end
    end
end
