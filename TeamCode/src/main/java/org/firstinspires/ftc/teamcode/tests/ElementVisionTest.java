package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.robot.ElementVision;

@TeleOp(name = "Element Vision Test", group = "Tests")
public class ElementVisionTest extends LinearOpMode {

    private ElementVision elementVision;

    @Override
    public void runOpMode() {

        // Initialize the Logitech webcam
        WebcamName elementCamera = hardwareMap.get(
                WebcamName.class,
                "logitech"
        );

        // Create your ElementVision system
        elementVision = new ElementVision(hardwareMap);

        telemetry.addLine("Element Vision Initialized");
        telemetry.addLine("Waiting for START...");
        telemetry.update();

        // Wait for the driver to press START
        waitForStart();

        if (isStopRequested()) {
            elementVision.close();
            return;
        }

        // Begin detecting colored objects
        elementVision.beginAutoFind();

        while (opModeIsActive()) {

            // Update detection
            elementVision.update();

            // Display detection results
            if (elementVision.elementDetected()) {

                telemetry.addLine("OBJECT DETECTED!");

                telemetry.addData(
                        "Horizontal Angle",
                        "%.2f degrees",
                        elementVision.getElementDeltaX()
                );

                telemetry.addData(
                        "Distance",
                        elementVision.getElementDistanceInches()
                );

            } else {

                telemetry.addLine("No objects detected");

            }

            telemetry.update();
        }

        // Close the camera when the OpMode ends
        elementVision.close();
    }
}