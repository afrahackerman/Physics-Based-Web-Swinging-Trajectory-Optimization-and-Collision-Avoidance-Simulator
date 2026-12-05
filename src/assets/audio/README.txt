City Rescue audio assets
========================

The game loads these original, procedurally generated WAV assets from
"assets\audio" beside the executable, falling back to the working directory:

- rescue_ambience.wav     Optional looping city/fire ambience (toggle with B)
- emergency.wav           Intro alert
- web_attach.wav          Web attachment
- web_release.wav         Web release
- swing.wav               First completed swing
- landing.wav             Goal landing
- rescue.wav              Rescue confirmation
- mission_success.wav     Success result
- mission_failure.wav     Failure result

The existing crash.wav remains in the project directory and plays once when a
crash occurs. Audio is optional; missing files are reported in the HUD and do
not prevent the game from starting. S toggles sound effects; B toggles
ambience. The ambient bed uses Windows MCI while one-shot effects use WinMM,
so ambience is not interrupted when a sound effect plays.
