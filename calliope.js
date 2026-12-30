bluetooth.onBluetoothConnected(function () {
    basic.showIcon(IconNames.Yes)
    music.play(music.stringPlayable("F - C5 - - - - - ", 300), music.PlaybackMode.UntilDone)
})
bluetooth.onBluetoothDisconnected(function () {
    basic.showIcon(IconNames.No)
    music.play(music.stringPlayable("C5 - F - - - - - ", 300), music.PlaybackMode.UntilDone)
})
input.onButtonEvent(Button.A, input.buttonEventValue(ButtonEvent.Down), function () {
    bluetooth.uartWriteLine("Button A")
})
input.onButtonEvent(Button.B, input.buttonEventValue(ButtonEvent.Down), function () {
    bluetooth.uartWriteLine("Button B")
})
bluetooth.onUartDataReceived(serial.delimiters(Delimiters.NewLine), function () {
    message = bluetooth.uartReadUntil(serial.delimiters(Delimiters.NewLine))
    music.play(music.stringPlayable("F - - - - - - - ", 300), music.PlaybackMode.UntilDone)
    basic.showString(message)
    bluetooth.uartWriteLine("OK")
})
let message = ""
bluetooth.startUartService()
basic.showIcon(IconNames.Happy)
