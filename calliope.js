bluetooth.onBluetoothConnected(function () {
    basic.showIcon(IconNames.Yes)
    JoyCar.light(ToggleSwitch.On)
    music.play(music.stringPlayable("F - C5 - - - - - ", 300), music.PlaybackMode.UntilDone)
})
bluetooth.onBluetoothDisconnected(function () {
    basic.showIcon(IconNames.No)
    JoyCar.light(ToggleSwitch.Off)
    music.play(music.stringPlayable("C5 - F - - - - - ", 300), music.PlaybackMode.UntilDone)
})
input.onButtonEvent(Button.A, input.buttonEventValue(ButtonEvent.Down), function () {
    bluetooth.uartWriteLine("Button A")
})
input.onButtonEvent(Button.B, input.buttonEventValue(ButtonEvent.Down), function () {
    bluetooth.uartWriteLine("Button B")
})
bluetooth.onUartDataReceived(serial.delimiters(Delimiters.NewLine), function () {
    action = bluetooth.uartReadUntil(serial.delimiters(Delimiters.NewLine))
    music.play(music.stringPlayable("F - - - - - - - ", 300), music.PlaybackMode.UntilDone)
    if (action == "FWD") {
        drive(FRLRDirection.Forward, 1);
    }
    else if (action == "FWDLEFT") {
        drive(FRLRDirection.Right, 0.36);
    }
    else if (action == "LEFT") {
        drive(FRLRDirection.Left, 0.72);
    }
    else if (action == "FWDRIGHT") {
        drive(FRLRDirection.Right, 0.36);
    }
    else if (action == "RIGHT") {
        drive(FRLRDirection.Right, 0.72);
    }
    else if (action == "BACK") {
        drive(FRLRDirection.Reverse, 0.1);
    }
    else if (action == "STOP") {
        JoyCar.stop(StopIntensity.Intense)
    }
    else {
        // do nothing
    }
    bluetooth.uartWriteLine("OK")
})
let action = ""
let startTime = 0
bluetooth.startUartService()
JoyCar.initJoyCar(RevisionMainboard.OnepThree)
JoyCar.initController(ControllerType.Calliope)
basic.showIcon(IconNames.Happy)

function drive(direction: FRLRDirection, seconds: number) {
    JoyCar.drive(direction, 20)
    control.waitMicros(seconds * 1000000)
    JoyCar.stop(StopIntensity.Intense)
}