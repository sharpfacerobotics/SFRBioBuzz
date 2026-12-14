/* Copyright (c) 2021 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.tuners;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import static org.firstinspires.ftc.teamcode.tests.RobotTestTeleOp.applyDeadband;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.Turret;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import bass.BassPlanner;
import bass.config.Configuration;
import bass.geometry.Node2D;
import bass.mapping.Bounds;
@TeleOp(name="PedroPoseTuner", group="Tuners")
public class PedroPoseTuner extends OpMode {
    private Drivetrain drivetrain;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private TelemetryManager panelsTelemetry;


    @Override
    public void init() {
        telemetry.addData("Status", "Initialized");
        drivetrain = new Drivetrain(hardwareMap);
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        PanelsConfigurables.INSTANCE.refreshClass(PedroPoseTuner.class);

    }
    @Override
    public void start() {
        drivetrain.follower.setPose(poseFactory.of(7.90625, 6.78125, 90));
    }
    @Override
    public void loop() {
        double axial = applyDeadband(-gamepad1.left_stick_y);
        double lateral = applyDeadband(gamepad1.left_stick_x);
        double yaw = applyDeadband(gamepad1.right_stick_x);

        drivetrain.simpleDrive(axial, lateral, yaw);
        drivetrain.follower.update();
        panelsTelemetry.addData("Status", "Running");
        panelsTelemetry.addData("x", drivetrain.follower.pose().x());
        panelsTelemetry.addData("y", drivetrain.follower.pose().y());
        panelsTelemetry.addData("yaw", Math.toDegrees(drivetrain.follower.pose().heading()));
        panelsTelemetry.update(telemetry);
    }
    private static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }

    private Pose nodeToPose(Node2D node) {
        return poseFactory.of(node.x, node.y, drivetrain.follower.pose().heading());
    }
}
