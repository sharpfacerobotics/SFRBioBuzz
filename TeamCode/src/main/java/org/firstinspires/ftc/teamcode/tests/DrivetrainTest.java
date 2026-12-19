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

package org.firstinspires.ftc.teamcode.tests;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import bass.BassPlanner;
import bass.config.Configuration;
import bass.geometry.Node2D;
import bass.mapping.Bounds;

@TeleOp(name="DriveTest", group="Tests")
public class DrivetrainTest extends OpMode {
    private Drivetrain drivetrain;
    private BassPlanner planner;
    private Configuration configuration = new Configuration(12, new Bounds(new Node2D(0,0), 141.5, 141.5));
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose parkPt = poseFactory.of(17.282, 92.257, 349.587);

    @Override
    public void init() {
        telemetry.addData("Status", "Initialized");
        drivetrain = new Drivetrain(hardwareMap);
        planner = new BassPlanner(configuration);

    }
    @Override
    public void start() {
        drivetrain.follower.setPose(poseFactory.of(7.90625, 6.78125, 90));
    }
    @Override
    public void loop() {
        double axial = Math.signum(-gamepad1.left_stick_y) * applyDeadband(-gamepad1.left_stick_y) * applyDeadband(-gamepad1.left_stick_y);
        double lateral = Math.signum(gamepad1.left_stick_x) * applyDeadband(gamepad1.left_stick_x) * applyDeadband(gamepad1.left_stick_x);
        double yaw = Math.signum(gamepad1.right_stick_x) * applyDeadband(gamepad1.right_stick_x) * applyDeadband(gamepad1.right_stick_x);
        if (gamepad1.left_trigger > 0.1) {
            axial = 0.2;
        }

        if (gamepad1.x) {
            lateral = -1.0;
            drivetrain.drive(axial, lateral, yaw);
        } else if (gamepad1.b) {
            lateral = 1.0;
            drivetrain.drive(axial, lateral, yaw);
        } else if (gamepad1.aWasPressed()) {
            planner.findPath(new Node2D(drivetrain.follower.pose().x(), drivetrain.follower.pose().y()), new Node2D(parkPt.x(), parkPt.y()), drivetrain.follower.pose().heading());
            List<Path> paths = new ArrayList<>();
            List<Node2D> pts = planner.getResultList();
            for (int i = 0; i < pts.size() - 1; ++i) {
                paths.add(line(nodeToPose(pts.get(i)), nodeToPose(pts.get(i+1))).tangent());
            }
            drivetrain.follower.follow(path(paths.toArray(new Path[0])));

        } else {
            if (!drivetrain.follower.following() || axial != 0.0 || lateral != 0.0 || yaw != 0.0) {
                drivetrain.drive(axial, lateral, yaw);
            }
        }
        drivetrain.follower.update();
        telemetry.addData("Status", "Running");
        telemetry.addData("axial", axial);
        telemetry.addData("lateral", lateral);
        telemetry.addData("yaw", yaw);
    }
    private static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }

    private Pose nodeToPose(Node2D node) {
        return poseFactory.of(node.x, node.y, drivetrain.follower.pose().heading());
    }
}
