# Renderer process: pure Tk UI, mirrors Electron's renderer layer.
# Talks to the main-process services ONLY through IpcBus channels; every
# hardware call returns immediately (async ops report back via events).
