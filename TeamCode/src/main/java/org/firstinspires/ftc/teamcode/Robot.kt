

package org.firstinspires.ftc.teamcode

import com.pedropathing.math.Pose
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.InstantCommand
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup
import com.seattlesolvers.solverslib.command.RunCommand
import com.seattlesolvers.solverslib.command.SequentialCommandGroup
import com.seattlesolvers.solverslib.command.WaitCommand
import com.seattlesolvers.solverslib.gamepad.GamepadEx
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.utils.Alliance
import org.firstinspires.ftc.teamcode.utils.TecDroidRobot
import org.firstinspires.ftc.teamcode.utils.extensions.a
import org.firstinspires.ftc.teamcode.utils.extensions.b
import org.firstinspires.ftc.teamcode.utils.extensions.dpadDown
import org.firstinspires.ftc.teamcode.utils.extensions.dpadUp
import org.firstinspires.ftc.teamcode.utils.extensions.leftBumper
import org.firstinspires.ftc.teamcode.utils.extensions.onFalse
import org.firstinspires.ftc.teamcode.utils.extensions.onTrue
import org.firstinspires.ftc.teamcode.utils.extensions.rightBumper
import org.firstinspires.ftc.teamcode.utils.extensions.whileTrue
import org.firstinspires.ftc.teamcode.utils.extensions.x

class Robot(
    private val alliance: Alliance,
    private val hardwareMap: HardwareMap,
    private val controller: GamepadEx,
    telemetry: Telemetry
) : TecDroidRobot(telemetry, hardwareMap) {

    private lateinit var leftMotor: DcMotorEx
    private lateinit var rightMotor: DcMotorEx
    private lateinit var intakeMotor: DcMotorEx
    private lateinit var launcherMotor: DcMotorEx
    private lateinit var feederServo: Servo
    private lateinit var pollenPusher: Servo

    private val driveLimit = 0.80
    private val launcherPower = 0.70
    private val intakePower = 0.70

    private val pollenPusherIn = 0.20
    private val pollenPusherOut = 0.80
    private val feederClosed = 0.20
    private val feederOpen = 0.80
    private val deadband = 0.05

    init {
        subsystemInitialization()
    }

    override fun subsystemInitialization() {
        leftMotor = hardwareMap.get(DcMotorEx::class.java, "leftMotor")
        rightMotor = hardwareMap.get(DcMotorEx::class.java, "rightMotor")
        intakeMotor = hardwareMap.get(DcMotorEx::class.java, "intakeMotor")
        launcherMotor = hardwareMap.get(DcMotorEx::class.java, "launcherMotor")
        feederServo = hardwareMap.get(Servo::class.java, "feederServo")
        pollenPusher = hardwareMap.get(Servo::class.java, "pollenPusher")

        leftMotor.direction = DcMotorSimple.Direction.FORWARD
        rightMotor.direction = DcMotorSimple.Direction.REVERSE
        launcherMotor.direction = DcMotorSimple.Direction.FORWARD
        intakeMotor.direction = DcMotorSimple.Direction.FORWARD

        listOf(leftMotor, rightMotor, launcherMotor, intakeMotor).forEach {
            it.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            it.power = 0.0
        }

        leftMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        rightMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        launcherMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
        intakeMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
    }

    override fun initLoop() {}

    override fun initTeleOp() {
        controller.a()
            .whileTrue(RunCommand({ intakeMotor.power = intakePower }))
            .onFalse(InstantCommand({ intakeMotor.power = 0.0 }))

        controller.b()
            .whileTrue(RunCommand({ intakeMotor.power = -intakePower }))
            .onFalse(InstantCommand({ intakeMotor.power = 0.0 }))

        controller.x()
            .whileTrue(RunCommand({ launcherMotor.power = -launcherPower }))
            .onFalse(InstantCommand({ launcherMotor.power = 0.0 }))

        controller.dpadUp().onTrue(
            InstantCommand({ pollenPusher.position = pollenPusherOut })
        )

        controller.dpadDown().onTrue(
            InstantCommand({ pollenPusher.position = pollenPusherIn })
        )

        controller.rightBumper().onTrue(
            InstantCommand({ feederServo.position = feederOpen })
        )

        controller.leftBumper().onTrue(
            InstantCommand({ feederServo.position = feederClosed })
        )
    }

    override fun run() {
        super.run()

        var forward = -controller.getLeftY()
        var turn = controller.getRightX()

        if (kotlin.math.abs(forward) < deadband) forward = 0.0
        if (kotlin.math.abs(turn) < deadband) turn = 0.0

        var leftPower = forward + turn
        var rightPower = forward - turn

        val denominator = maxOf(
            1.0,
            kotlin.math.abs(leftPower),
            kotlin.math.abs(rightPower)
        )

        leftPower = (leftPower / denominator) * driveLimit
        rightPower = (rightPower / denominator) * driveLimit

        leftMotor.power = leftPower
        rightMotor.power = rightPower
    }

    // AUTONOMOUS

    fun driveForward(power: Double, seconds: Double): Command {
        val motorPower = power.coerceIn(-1.0, 1.0)

        return SequentialCommandGroup(
            ParallelDeadlineGroup(
                WaitCommand((seconds * 1000).toLong()),
                RunCommand({
                    leftMotor.power = motorPower
                    rightMotor.power = motorPower
                })
            ),
            InstantCommand({
                leftMotor.power = 0.0
                rightMotor.power = 0.0
            })
        )
    }

    fun driveBackward(power: Double, seconds: Double): Command {
        return driveForward(-kotlin.math.abs(power), seconds)
    }

    fun runIntake(seconds: Double): Command {
        return SequentialCommandGroup(
            ParallelDeadlineGroup(
                WaitCommand((seconds * 1000).toLong()),
                RunCommand({
                    intakeMotor.power = intakePower
                })
            ),
            InstantCommand({
                intakeMotor.power = 0.0
            })
        )
    }

    fun runLauncher(seconds: Double): Command {
        return SequentialCommandGroup(
            ParallelDeadlineGroup(
                WaitCommand((seconds * 1000).toLong()),
                RunCommand({
                    launcherMotor.power = -launcherPower
                })
            ),
            InstantCommand({
                launcherMotor.power = 0.0
            })
        )
    }

    fun openFeeder(): Command {
        return InstantCommand({
            feederServo.position = feederOpen
        })
    }

    fun closeFeeder(): Command {
        return InstantCommand({
            feederServo.position = feederClosed
        })
    }

    fun pushPollen(): Command {
        return InstantCommand({
            pollenPusher.position = pollenPusherOut
        })
    }

    fun resetPollenPusher(): Command {
        return InstantCommand({
            pollenPusher.position = pollenPusherIn
        })
    }

    fun runAutoLoop() {
        super.run()
    }

    override fun initAuto(startingPose: Pose) {}

    override fun onEnd() {
        leftMotor.power = 0.0
        rightMotor.power = 0.0
        launcherMotor.power = 0.0
        intakeMotor.power = 0.0
    }

    override fun printTelemetry() {
        pTelemetry.addData("Drive left", leftMotor.power)
        pTelemetry.addData("Drive right", rightMotor.power)
        pTelemetry.addData("Launcher", launcherMotor.power)
        pTelemetry.addData("Intake", intakeMotor.power)
        pTelemetry.addData("Pollen pusher", pollenPusher.position)
        pTelemetry.addData("Feeder", feederServo.position)
    }

    override fun followPathCMD(
        path: com.pedropathing.paths.Path,
        holdEnd: Boolean,
        maxPower: Double
    ): Command {
        return InstantCommand()
    }
}
