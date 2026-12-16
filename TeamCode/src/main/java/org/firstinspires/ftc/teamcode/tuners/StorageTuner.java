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

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Lights;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Storage;
import org.firstinspires.ftc.teamcode.robot.Trigger;

import java.util.ArrayList;

import dalvik.system.DelegateLastClassLoader;

@Configurable
@TeleOp(name="StorageTuner", group="Tuners")
public class StorageTuner extends OpMode {
    private RobotHardware robot = new RobotHardware();
    public static double intakePassthroughTime = 0.05;
    public static double exitPassthroughTime = 0.002;
    private Storage storage;
    private Intake intake;
    private Trigger trigger;
    private Lights lights;
    private PollenLauncher launcher;
    private ArrayList<Double> timerlist = new ArrayList<Double>();
    private ElapsedTime timer = new ElapsedTime();
    @Override
    public void init() {
        robot.initStorageBeams(hardwareMap);
        robot.initLights(hardwareMap);
        robot.initIntakeTrigger(hardwareMap);
        robot.initLaunchMotor(hardwareMap);
        trigger = new Trigger(robot.triggerMotor);
        lights = new Lights(robot.light);
        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        storage = new Storage(robot, lights);
    }
    @Override
    public void loop() {
        intake.updateIntake(gamepad1.a || gamepad1.b || gamepad1.y, false, gamepad1.x);
        if (gamepad1.b) {
            trigger.fire(launcher.goodShooterConfig(), true);
        } else if (gamepad1.y) {
            trigger.fire(true, true);
        }
        else if (gamepad1.x) {
            trigger.reverse();
        } else {
            trigger.stopFiring();
        }
        if (gamepad1.rightBumperWasPressed()) {
            storage.resetAmt();
        }
        if (!robot.exitPollenBeam.getState() && !storage.exitPollenFrontBeamWasBroken) {
            timerlist.add(timer.seconds());
            timer.reset();
        }
        //launcher.setLauncher(1500);
        storage.readBeamBreaks();
        storage.setIntakePassthroughTime(intakePassthroughTime);
        storage.setExitPassthroughTime(exitPassthroughTime);
        for (double time : timerlist) {
            telemetry.addData("time", time);
        }
        telemetry.addData("amt in", storage.getAmt());
        telemetry.addData("queue", robot.intakeQueueBeam.getState());
        telemetry.addData("exit", robot.exitPollenBeam.getState());

    }
}
