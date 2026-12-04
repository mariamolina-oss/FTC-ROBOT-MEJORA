

package org.firstinspires.ftc.teamcode

import com.pedropathing.math.Pose
import com.seattlesolvers.solverslib.command.CommandOpMode
import com.seattlesolvers.solverslib.command.SequentialCommandGroup
import com.seattlesolvers.solverslib.command.WaitCommand
import com.seattlesolvers.solverslib.gamepad.GamepadEx
import org.firstinspires.ftc.teamcode.utils.Alliance

open class AutonomousBuilder(
    private val alliance: Alliance
) : CommandOpMode() {

    private lateinit var controller: GamepadEx
    private lateinit var robot: Robot
    private lateinit var autonomousCommand: SequentialCommandGroup

    override fun initialize() {
        super.reset()

        controller = GamepadEx(gamepad1)

        robot = Robot(
            alliance,
            hardwareMap,
            controller,
            telemetry
        )

        robot.initAuto(Pose(0.0, 0.0, 0.0))

        autonomousCommand = SequentialCommandGroup(

            // 1. Salir de la zona inicial
            robot.driveForward(0.30, 1.2),

            // 2. Recoger POLLEN
            robot.runIntake(1.5),

            // 3. Encender launcher
            robot.runLauncher(1.2),

            // 4. Abrir feeder
            robot.openFeeder(),

            // 5. Empujar POLLEN
            robot.pushPollen(),

            // 6. Esperar 0.7 segundos
            WaitCommand(700),

            // 7. Retirar empujador
            robot.resetPollenPusher(),

            // 8. Cerrar feeder
            robot.closeFeeder(),

            // 9. Retroceder
            robot.driveBackward(0.25, 0.8)
        )

        waitForStart()
        autonomousCommand.schedule()
    }

    override fun initialize_loop() {
        robot.initLoop()
    }

    override fun run() {
        robot.runAutoLoop()
    }

    override fun end() {
        robot.onEnd()
    }
}
