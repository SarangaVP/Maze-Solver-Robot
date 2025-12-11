PlatformIO / Build Instructions

Quick steps to use the PlatformIO toolbar and tasks in VS Code:

1) Open PlatformIO Home
- In VS Code, click the PlatformIO icon in the Activity Bar (left), or press Ctrl+Shift+P and run `PlatformIO: Home`.

2) Use toolbar buttons
- PlatformIO Home shows easy Build / Upload / Monitor buttons for the current project.

3) Use the VS Code Task runner (added to the workspace)
- Open Terminal → Run Task... and pick one of:
  - `Build (PlatformIO)` (default build, also bound to Ctrl+Shift+B)
  - `Clean (PlatformIO)`
  - `Upload (auto)` or `Upload (COM)` (edit COM3 if needed)

4) Command-line wrapper
- A convenience script is at `MazeSolver/build.ps1`. Examples (run from project root):

  # Build
  .\\MazeSolver\\build.ps1 -action build

  # Clean
  .\\MazeSolver\\build.ps1 -action clean

  # Upload (auto-detect port)
  .\\MazeSolver\\build.ps1 -action upload

  # Upload (specific COM port)
  .\\MazeSolver\\build.ps1 -action upload -port COM3

5) If you don't see the PlatformIO Activity Bar icon
- Ensure the PlatformIO extension is installed (it already is).
- Show Activity Bar: View → Appearance → Show Activity Bar.
- If you still can't find PlatformIO, open the Command Palette and run `PlatformIO: Home`.

6) Serial port not detected
- Connect the board via USB and install any required drivers (Windows Device Manager).
- Re-run upload task or use `python -m serial.tools.list_ports` to list COM ports.

If you want, I can also add a `.vscode/launch.json` to bind upload to a debugger launch action or customize the default COM port in the tasks. Let me know which you prefer.